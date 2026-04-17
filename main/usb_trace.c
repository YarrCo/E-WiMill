#include "usb_trace.h"

#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#define TAG "USBTRACE"
#define USB_TRACE_BUFFER_BYTES_DEFAULT (512 * 1024)
#define USB_TRACE_BUFFER_BYTES_FALLBACK (256 * 1024)
#define USB_TRACE_HOST_LOST_TIMEOUT_MS 3000
#define USB_TRACE_HOST_IDLE_THRESHOLD_MS 1000
#define USB_TRACE_MEDIA_ACTIVE_THRESHOLD_MS 1500
#define USB_TRACE_BURST_GAP_MS 100
#define USB_TRACE_TIMER_PERIOD_US 500000
#define USB_TRACE_LOG_DIR "/sdcard/logs/usb"

typedef struct {
    bool initialized;
    bool session_active;
    bool usb_attached;
    bool host_connected;
    bool has_activity;
    bool last_save_ok;
    uint32_t buffer_bytes;
    uint32_t entry_capacity;
    uint32_t first_index;
    uint32_t entry_count;
    uint32_t write_index;
    uint32_t next_seq;
    uint32_t lost_events;
    uint32_t read10_count;
    uint32_t write10_count;
    uint32_t flush_count;
    uint32_t other_scsi_count;
    uint32_t error_count;
    uint32_t first_activity_ms;
    uint32_t last_saved_log_index;
    uint32_t current_burst_events;
    uint32_t max_burst_events;
    uint32_t max_idle_gap_ms;
    uint64_t bytes_read;
    uint64_t bytes_written;
    int64_t session_start_us;
    int64_t session_end_us;
    int64_t last_activity_us;
    int64_t last_scsi_us;
    int64_t last_read_us;
    int64_t last_write_us;
    int64_t last_flush_us;
    char last_saved_path[96];
} usb_trace_state_t;

static usb_trace_entry_t *s_entries = NULL;
static usb_trace_state_t s_state = {0};
static portMUX_TYPE s_trace_mux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_ctrl_mutex = NULL;
static esp_timer_handle_t s_poll_timer = NULL;

static uint32_t elapsed_ms_from_start_locked(int64_t now_us)
{
    if (!s_state.session_active || s_state.session_start_us <= 0 || now_us <= s_state.session_start_us) {
        return 0;
    }
    return (uint32_t)((now_us - s_state.session_start_us) / 1000ULL);
}

static uint32_t elapsed_ms_since_us(int64_t from_us, int64_t now_us)
{
    if (from_us <= 0 || now_us <= from_us) {
        return 0;
    }
    return (uint32_t)((now_us - from_us) / 1000ULL);
}

static usb_trace_result_t trace_result_from_err(esp_err_t err)
{
    return err == ESP_OK ? USB_TRACE_RESULT_OK : USB_TRACE_RESULT_ERROR;
}

static void append_entry_locked(usb_trace_event_type_t type,
                                uint8_t opcode,
                                uint32_t lba,
                                uint32_t blocks,
                                uint32_t bytes,
                                uint16_t offset,
                                usb_trace_result_t result,
                                int32_t error_code,
                                int64_t now_us)
{
    if (!s_entries || s_state.entry_capacity == 0 || !s_state.session_active) {
        return;
    }

    usb_trace_entry_t *entry = &s_entries[s_state.write_index];
    memset(entry, 0, sizeof(*entry));
    entry->seq = s_state.next_seq++;
    entry->t_ms = elapsed_ms_from_start_locked(now_us);
    entry->lba = lba;
    entry->blocks = blocks;
    entry->bytes = bytes;
    entry->offset = offset;
    entry->type = (uint8_t)type;
    entry->opcode = opcode;
    entry->result = (uint8_t)result;
    entry->error_code = error_code;

    if (s_state.entry_count == s_state.entry_capacity) {
        s_state.first_index = (s_state.first_index + 1U) % s_state.entry_capacity;
        s_state.lost_events++;
    } else {
        s_state.entry_count++;
    }
    s_state.write_index = (s_state.write_index + 1U) % s_state.entry_capacity;
}

static void maybe_log_host_lost_locked(int64_t now_us)
{
    if (!s_state.session_active || !s_state.usb_attached || !s_state.host_connected || s_state.last_scsi_us <= 0) {
        return;
    }
    if (elapsed_ms_since_us(s_state.last_scsi_us, now_us) < USB_TRACE_HOST_LOST_TIMEOUT_MS) {
        return;
    }

    s_state.host_connected = false;
    append_entry_locked(USB_TRACE_EVENT_HOST_LOST,
                        0,
                        0,
                        0,
                        0,
                        0,
                        USB_TRACE_RESULT_OK,
                        0,
                        now_us);
}

static void note_scsi_activity_locked(int64_t now_us)
{
    maybe_log_host_lost_locked(now_us);

    if (!s_state.host_connected) {
        s_state.host_connected = true;
        append_entry_locked(USB_TRACE_EVENT_HOST_SEEN,
                            0,
                            0,
                            0,
                            0,
                            0,
                            USB_TRACE_RESULT_OK,
                            0,
                            now_us);
    }

    if (!s_state.has_activity) {
        s_state.has_activity = true;
        s_state.first_activity_ms = elapsed_ms_from_start_locked(now_us);
        s_state.current_burst_events = 1;
        s_state.max_burst_events = 1;
    } else {
        uint32_t gap_ms = elapsed_ms_since_us(s_state.last_scsi_us, now_us);
        if (gap_ms > s_state.max_idle_gap_ms) {
            s_state.max_idle_gap_ms = gap_ms;
        }
        if (gap_ms <= USB_TRACE_BURST_GAP_MS) {
            s_state.current_burst_events++;
        } else {
            s_state.current_burst_events = 1;
        }
        if (s_state.current_burst_events > s_state.max_burst_events) {
            s_state.max_burst_events = s_state.current_burst_events;
        }
    }

    s_state.last_scsi_us = now_us;
    s_state.last_activity_us = now_us;
    s_state.session_end_us = now_us;
}

static void record_scsi_event(usb_trace_event_type_t type,
                              uint8_t opcode,
                              uint32_t lba,
                              uint32_t blocks,
                              uint32_t bytes,
                              uint16_t offset,
                              bool count_as_other,
                              bool count_as_flush,
                              bool count_as_read,
                              bool count_as_write,
                              esp_err_t result)
{
    int64_t now_us = esp_timer_get_time();

    portENTER_CRITICAL(&s_trace_mux);
    if (!s_state.session_active) {
        portEXIT_CRITICAL(&s_trace_mux);
        return;
    }

    note_scsi_activity_locked(now_us);

    if (count_as_read) {
        s_state.read10_count++;
        s_state.bytes_read += bytes;
        s_state.last_read_us = now_us;
    }
    if (count_as_write) {
        s_state.write10_count++;
        s_state.bytes_written += bytes;
        s_state.last_write_us = now_us;
    }
    if (count_as_flush) {
        s_state.flush_count++;
        s_state.last_flush_us = now_us;
    }
    if (count_as_other) {
        s_state.other_scsi_count++;
    }
    if (result != ESP_OK) {
        s_state.error_count++;
    }

    append_entry_locked(type,
                        opcode,
                        lba,
                        blocks,
                        bytes,
                        offset,
                        trace_result_from_err(result),
                        result == ESP_OK ? 0 : result,
                        now_us);
    portEXIT_CRITICAL(&s_trace_mux);
}

static void reset_session_locked(bool usb_attached, int64_t now_us)
{
    s_state.session_active = usb_attached;
    s_state.usb_attached = usb_attached;
    s_state.host_connected = false;
    s_state.has_activity = false;
    s_state.last_save_ok = false;
    s_state.first_index = 0;
    s_state.entry_count = 0;
    s_state.write_index = 0;
    s_state.next_seq = 1;
    s_state.lost_events = 0;
    s_state.read10_count = 0;
    s_state.write10_count = 0;
    s_state.flush_count = 0;
    s_state.other_scsi_count = 0;
    s_state.error_count = 0;
    s_state.first_activity_ms = 0;
    s_state.last_saved_log_index = 0;
    s_state.current_burst_events = 0;
    s_state.max_burst_events = 0;
    s_state.max_idle_gap_ms = 0;
    s_state.bytes_read = 0;
    s_state.bytes_written = 0;
    s_state.session_start_us = now_us;
    s_state.session_end_us = now_us;
    s_state.last_activity_us = 0;
    s_state.last_scsi_us = 0;
    s_state.last_read_us = 0;
    s_state.last_write_us = 0;
    s_state.last_flush_us = 0;
    s_state.last_saved_path[0] = '\0';
}

static void usb_trace_timer_cb(void *arg)
{
    (void)arg;
    int64_t now_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_trace_mux);
    maybe_log_host_lost_locked(now_us);
    portEXIT_CRITICAL(&s_trace_mux);
}

static esp_err_t ensure_log_dir(void)
{
    if (mkdir("/sdcard/logs", 0777) != 0 && errno != EEXIST) {
        return ESP_FAIL;
    }
    if (mkdir(USB_TRACE_LOG_DIR, 0777) != 0 && errno != EEXIST) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static uint32_t find_next_log_index(void)
{
    char path[128];
    struct stat st;

    for (uint32_t idx = 1; idx < 1000000; ++idx) {
        snprintf(path, sizeof(path), USB_TRACE_LOG_DIR "/Log%lu.txt", (unsigned long)idx);
        if (stat(path, &st) != 0) {
            return idx;
        }
    }
    return 0;
}

static const usb_trace_entry_t *entry_at_locked(uint32_t logical_index)
{
    if (!s_entries || logical_index >= s_state.entry_count || s_state.entry_capacity == 0) {
        return NULL;
    }
    uint32_t physical = (s_state.first_index + logical_index) % s_state.entry_capacity;
    return &s_entries[physical];
}

static void format_entry_line(const usb_trace_entry_t *entry, char *line, size_t line_len)
{
    const char *type_name = usb_trace_event_name((usb_trace_event_type_t)entry->type);
    const char *opcode_name = usb_trace_opcode_name(entry->opcode);
    const char *result_name = usb_trace_result_name((usb_trace_result_t)entry->result);

    if (!line || line_len == 0 || !entry) {
        return;
    }

    if (entry->type == USB_TRACE_EVENT_READ10 || entry->type == USB_TRACE_EVENT_WRITE10) {
        snprintf(line,
                 line_len,
                 "#%lu | t=%lu ms | %s | lba=%lu | blocks=%lu | bytes=%lu | offset=%u | opcode=%s (0x%02X) | result=%s%s",
                 (unsigned long)entry->seq,
                 (unsigned long)entry->t_ms,
                 type_name,
                 (unsigned long)entry->lba,
                 (unsigned long)entry->blocks,
                 (unsigned long)entry->bytes,
                 (unsigned)entry->offset,
                 opcode_name,
                 (unsigned)entry->opcode,
                 result_name,
                 entry->error_code ? " | error=1" : "");
        return;
    }

    snprintf(line,
             line_len,
             "#%lu | t=%lu ms | %s | opcode=%s (0x%02X) | bytes=%lu | result=%s%s",
             (unsigned long)entry->seq,
             (unsigned long)entry->t_ms,
             type_name,
             opcode_name,
             (unsigned)entry->opcode,
             (unsigned long)entry->bytes,
             result_name,
             entry->error_code ? " | error=1" : "");
}

esp_err_t usb_trace_init(void)
{
    if (s_state.initialized) {
        return ESP_OK;
    }

    s_ctrl_mutex = xSemaphoreCreateMutex();
    if (!s_ctrl_mutex) {
        return ESP_ERR_NO_MEM;
    }

    s_entries = heap_caps_malloc(USB_TRACE_BUFFER_BYTES_DEFAULT, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_entries) {
        s_state.buffer_bytes = USB_TRACE_BUFFER_BYTES_DEFAULT;
    } else {
        s_entries = heap_caps_malloc(USB_TRACE_BUFFER_BYTES_FALLBACK, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (s_entries) {
            s_state.buffer_bytes = USB_TRACE_BUFFER_BYTES_FALLBACK;
        }
    }

    if (!s_entries) {
        ESP_LOGE(TAG, "Failed to allocate USB trace buffer");
        return ESP_ERR_NO_MEM;
    }

    memset(s_entries, 0, s_state.buffer_bytes);
    s_state.entry_capacity = s_state.buffer_bytes / sizeof(usb_trace_entry_t);

    const esp_timer_create_args_t timer_args = {
        .callback = usb_trace_timer_cb,
        .name = "usb_trace_poll",
        .skip_unhandled_events = true,
    };
    esp_err_t err = esp_timer_create(&timer_args, &s_poll_timer);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_timer_start_periodic(s_poll_timer, USB_TRACE_TIMER_PERIOD_US);
    if (err != ESP_OK) {
        return err;
    }

    s_state.initialized = true;
    s_state.last_saved_path[0] = '\0';
    ESP_LOGI(TAG,
             "USB trace buffer ready: %lu bytes, %lu entries",
             (unsigned long)s_state.buffer_bytes,
             (unsigned long)s_state.entry_capacity);
    return ESP_OK;
}

void usb_trace_session_begin(void)
{
    int64_t now_us = esp_timer_get_time();

    if (!s_state.initialized) {
        return;
    }

    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    portENTER_CRITICAL(&s_trace_mux);
    reset_session_locked(true, now_us);
    append_entry_locked(USB_TRACE_EVENT_MSC_ATTACH,
                        0,
                        0,
                        0,
                        0,
                        0,
                        USB_TRACE_RESULT_OK,
                        0,
                        now_us);
    portEXIT_CRITICAL(&s_trace_mux);
    xSemaphoreGive(s_ctrl_mutex);
}

void usb_trace_session_end(void)
{
    int64_t now_us = esp_timer_get_time();

    if (!s_state.initialized) {
        return;
    }

    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    portENTER_CRITICAL(&s_trace_mux);
    if (!s_state.session_active) {
        portEXIT_CRITICAL(&s_trace_mux);
        xSemaphoreGive(s_ctrl_mutex);
        return;
    }
    maybe_log_host_lost_locked(now_us);
    append_entry_locked(USB_TRACE_EVENT_MSC_DETACH,
                        0,
                        0,
                        0,
                        0,
                        0,
                        USB_TRACE_RESULT_OK,
                        0,
                        now_us);
    s_state.usb_attached = false;
    s_state.host_connected = false;
    s_state.session_end_us = now_us;
    portEXIT_CRITICAL(&s_trace_mux);
    xSemaphoreGive(s_ctrl_mutex);
}

void usb_trace_clear(void)
{
    int64_t now_us = esp_timer_get_time();

    if (!s_state.initialized) {
        return;
    }

    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);
    portENTER_CRITICAL(&s_trace_mux);
    reset_session_locked(s_state.usb_attached, now_us);
    if (s_state.usb_attached) {
        append_entry_locked(USB_TRACE_EVENT_MSC_ATTACH,
                            0,
                            0,
                            0,
                            0,
                            0,
                            USB_TRACE_RESULT_OK,
                            0,
                            now_us);
    }
    portEXIT_CRITICAL(&s_trace_mux);
    xSemaphoreGive(s_ctrl_mutex);
}

void usb_trace_record_read10(uint32_t lba, uint32_t offset, uint32_t bytes, uint32_t block_size, esp_err_t result)
{
    uint32_t blocks = block_size ? (bytes / block_size) : 0;
    record_scsi_event(USB_TRACE_EVENT_READ10,
                      0x28,
                      lba,
                      blocks,
                      bytes,
                      (uint16_t)offset,
                      false,
                      false,
                      true,
                      false,
                      result);
}

void usb_trace_record_write10(uint32_t lba, uint32_t offset, uint32_t bytes, uint32_t block_size, esp_err_t result)
{
    uint32_t blocks = block_size ? (bytes / block_size) : 0;
    record_scsi_event(USB_TRACE_EVENT_WRITE10,
                      0x2A,
                      lba,
                      blocks,
                      bytes,
                      (uint16_t)offset,
                      false,
                      false,
                      false,
                      true,
                      result);
}

void usb_trace_record_flush(esp_err_t result)
{
    record_scsi_event(USB_TRACE_EVENT_FLUSH, 0x35, 0, 0, 0, 0, false, true, false, false, result);
}

void usb_trace_record_test_unit_ready(esp_err_t result)
{
    record_scsi_event(USB_TRACE_EVENT_TEST_UNIT_READY, 0x00, 0, 0, 0, 0, true, false, false, false, result);
}

void usb_trace_record_inquiry(esp_err_t result)
{
    record_scsi_event(USB_TRACE_EVENT_INQUIRY, 0x12, 0, 0, 36, 0, true, false, false, false, result);
}

void usb_trace_record_read_capacity(esp_err_t result)
{
    record_scsi_event(USB_TRACE_EVENT_READ_CAPACITY, 0x25, 0, 0, 8, 0, true, false, false, false, result);
}

void usb_trace_record_mode_sense(uint8_t opcode, uint32_t bytes, esp_err_t result)
{
    record_scsi_event(USB_TRACE_EVENT_MODE_SENSE, opcode, 0, 0, bytes, 0, true, false, false, false, result);
}

void usb_trace_record_prevent_allow_medium_removal(esp_err_t result)
{
    record_scsi_event(USB_TRACE_EVENT_PREVENT_ALLOW_MEDIUM_REMOVAL, 0x1E, 0, 0, 0, 0, true, false, false, false, result);
}

void usb_trace_record_synchronize_cache(esp_err_t result)
{
    record_scsi_event(USB_TRACE_EVENT_SYNCHRONIZE_CACHE, 0x35, 0, 0, 0, 0, true, true, false, false, result);
}

void usb_trace_record_start_stop(uint8_t opcode, uint32_t bytes, esp_err_t result)
{
    record_scsi_event(USB_TRACE_EVENT_START_STOP, opcode ? opcode : 0x1B, 0, 0, bytes, 0, true, false, false, false, result);
}

void usb_trace_record_other_scsi(uint8_t opcode, uint32_t bytes, esp_err_t result)
{
    record_scsi_event(USB_TRACE_EVENT_OTHER_SCSI, opcode, 0, 0, bytes, 0, true, false, false, false, result);
}

void usb_trace_snapshot(usb_trace_snapshot_t *out_snapshot)
{
    int64_t now_us = esp_timer_get_time();

    if (!out_snapshot) {
        return;
    }

    memset(out_snapshot, 0, sizeof(*out_snapshot));
    out_snapshot->initialized = s_state.initialized;
    if (!s_state.initialized) {
        return;
    }

    portENTER_CRITICAL(&s_trace_mux);
    maybe_log_host_lost_locked(now_us);

    out_snapshot->initialized = s_state.initialized;
    out_snapshot->session_active = s_state.session_active;
    out_snapshot->usb_attached = s_state.usb_attached;
    out_snapshot->host_connected = s_state.host_connected;
    out_snapshot->host_idle = s_state.host_connected &&
                              elapsed_ms_since_us(s_state.last_scsi_us, now_us) >= USB_TRACE_HOST_IDLE_THRESHOLD_MS;
    out_snapshot->media_active = s_state.usb_attached &&
                                 ((s_state.last_read_us > 0 &&
                                   elapsed_ms_since_us(s_state.last_read_us, now_us) <= USB_TRACE_MEDIA_ACTIVE_THRESHOLD_MS) ||
                                  (s_state.last_write_us > 0 &&
                                   elapsed_ms_since_us(s_state.last_write_us, now_us) <= USB_TRACE_MEDIA_ACTIVE_THRESHOLD_MS) ||
                                  (s_state.last_flush_us > 0 &&
                                   elapsed_ms_since_us(s_state.last_flush_us, now_us) <= USB_TRACE_MEDIA_ACTIVE_THRESHOLD_MS));
    out_snapshot->can_save_snapshot = !s_state.usb_attached && s_state.entry_count > 0;
    out_snapshot->can_clear = true;
    out_snapshot->last_save_ok = s_state.last_save_ok;
    out_snapshot->buffer_bytes = s_state.buffer_bytes;
    out_snapshot->entry_capacity = s_state.entry_capacity;
    out_snapshot->entries_stored = s_state.entry_count;
    out_snapshot->total_events = s_state.next_seq > 0 ? (s_state.next_seq - 1U) : 0;
    out_snapshot->lost_events = s_state.lost_events;
    out_snapshot->session_duration_ms = s_state.session_active
                                            ? elapsed_ms_from_start_locked(s_state.usb_attached ? now_us : s_state.session_end_us)
                                            : 0;
    out_snapshot->first_activity_ms = s_state.first_activity_ms;
    out_snapshot->last_activity_ms = elapsed_ms_from_start_locked(s_state.last_activity_us);
    out_snapshot->last_read_ms = elapsed_ms_from_start_locked(s_state.last_read_us);
    out_snapshot->last_write_ms = elapsed_ms_from_start_locked(s_state.last_write_us);
    out_snapshot->last_flush_ms = elapsed_ms_from_start_locked(s_state.last_flush_us);
    out_snapshot->last_scsi_ms = elapsed_ms_from_start_locked(s_state.last_scsi_us);
    out_snapshot->max_idle_gap_ms = s_state.max_idle_gap_ms;
    out_snapshot->max_burst_events = s_state.max_burst_events;
    out_snapshot->read10_count = s_state.read10_count;
    out_snapshot->write10_count = s_state.write10_count;
    out_snapshot->flush_count = s_state.flush_count;
    out_snapshot->other_scsi_count = s_state.other_scsi_count;
    out_snapshot->error_count = s_state.error_count;
    out_snapshot->bytes_read = s_state.bytes_read;
    out_snapshot->bytes_written = s_state.bytes_written;
    out_snapshot->last_saved_log_index = s_state.last_saved_log_index;
    memcpy(out_snapshot->last_saved_path, s_state.last_saved_path, sizeof(out_snapshot->last_saved_path));

    size_t copy_count = s_state.entry_count;
    if (copy_count > USB_TRACE_RECENT_MAX) {
        copy_count = USB_TRACE_RECENT_MAX;
    }
    out_snapshot->recent_count = copy_count;
    for (size_t i = 0; i < copy_count; ++i) {
        uint32_t logical_index = s_state.entry_count - (uint32_t)copy_count + (uint32_t)i;
        const usb_trace_entry_t *src = entry_at_locked(logical_index);
        if (src) {
            out_snapshot->recent[i] = *src;
        }
    }
    portEXIT_CRITICAL(&s_trace_mux);
}

esp_err_t usb_trace_save_to_sd(char *out_path, size_t out_path_len, uint32_t *out_log_index)
{
    if (!s_state.initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    xSemaphoreTake(s_ctrl_mutex, portMAX_DELAY);

    portENTER_CRITICAL(&s_trace_mux);
    bool can_save = !s_state.usb_attached && s_state.entry_count > 0;
    uint32_t entry_count = s_state.entry_count;
    uint32_t first_index = s_state.first_index;
    uint32_t entry_capacity = s_state.entry_capacity;
    uint32_t buffer_bytes = s_state.buffer_bytes;
    uint32_t lost_events = s_state.lost_events;
    uint32_t read10_count = s_state.read10_count;
    uint32_t write10_count = s_state.write10_count;
    uint32_t flush_count = s_state.flush_count;
    uint32_t other_scsi_count = s_state.other_scsi_count;
    uint32_t error_count = s_state.error_count;
    uint32_t session_duration_ms = elapsed_ms_from_start_locked(s_state.session_end_us);
    uint32_t first_activity_ms = s_state.first_activity_ms;
    uint32_t last_activity_ms = elapsed_ms_from_start_locked(s_state.last_activity_us);
    uint32_t max_idle_gap_ms = s_state.max_idle_gap_ms;
    uint32_t max_burst_events = s_state.max_burst_events;
    uint64_t bytes_read = s_state.bytes_read;
    uint64_t bytes_written = s_state.bytes_written;
    portEXIT_CRITICAL(&s_trace_mux);

    if (!can_save) {
        portENTER_CRITICAL(&s_trace_mux);
        s_state.last_save_ok = false;
        portEXIT_CRITICAL(&s_trace_mux);
        xSemaphoreGive(s_ctrl_mutex);
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ensure_log_dir();
    if (err != ESP_OK) {
        portENTER_CRITICAL(&s_trace_mux);
        s_state.last_save_ok = false;
        portEXIT_CRITICAL(&s_trace_mux);
        xSemaphoreGive(s_ctrl_mutex);
        return err;
    }

    uint32_t log_index = find_next_log_index();
    if (log_index == 0) {
        portENTER_CRITICAL(&s_trace_mux);
        s_state.last_save_ok = false;
        portEXIT_CRITICAL(&s_trace_mux);
        xSemaphoreGive(s_ctrl_mutex);
        return ESP_FAIL;
    }

    char path[96];
    snprintf(path, sizeof(path), USB_TRACE_LOG_DIR "/Log%lu.txt", (unsigned long)log_index);

    FILE *fp = fopen(path, "w");
    if (!fp) {
        portENTER_CRITICAL(&s_trace_mux);
        s_state.last_save_ok = false;
        portEXIT_CRITICAL(&s_trace_mux);
        xSemaphoreGive(s_ctrl_mutex);
        return ESP_FAIL;
    }

    fprintf(fp, "USB MSC TRACE LOG %lu\n", (unsigned long)log_index);
    fprintf(fp, "buffer_bytes=%lu\n", (unsigned long)buffer_bytes);
    fprintf(fp, "entry_capacity=%lu\n", (unsigned long)entry_capacity);
    fprintf(fp, "event_count=%lu\n", (unsigned long)entry_count);
    fprintf(fp, "lost_events=%lu\n", (unsigned long)lost_events);
    fprintf(fp, "duration_ms=%lu\n", (unsigned long)session_duration_ms);
    fprintf(fp, "first_activity_ms=%lu\n", (unsigned long)first_activity_ms);
    fprintf(fp, "last_activity_ms=%lu\n", (unsigned long)last_activity_ms);
    fprintf(fp, "read10_count=%lu\n", (unsigned long)read10_count);
    fprintf(fp, "write10_count=%lu\n", (unsigned long)write10_count);
    fprintf(fp, "flush_count=%lu\n", (unsigned long)flush_count);
    fprintf(fp, "other_scsi_count=%lu\n", (unsigned long)other_scsi_count);
    fprintf(fp, "bytes_read=%llu\n", (unsigned long long)bytes_read);
    fprintf(fp, "bytes_written=%llu\n", (unsigned long long)bytes_written);
    fprintf(fp, "error_count=%lu\n", (unsigned long)error_count);
    fprintf(fp, "max_idle_gap_ms=%lu\n", (unsigned long)max_idle_gap_ms);
    fprintf(fp, "max_burst_events=%lu\n", (unsigned long)max_burst_events);
    fprintf(fp, "\n");

    for (uint32_t i = 0; i < entry_count; ++i) {
        uint32_t physical = (first_index + i) % entry_capacity;
        char line[256];
        format_entry_line(&s_entries[physical], line, sizeof(line));
        fprintf(fp, "%s\n", line);
    }

    fclose(fp);

    portENTER_CRITICAL(&s_trace_mux);
    s_state.last_saved_log_index = log_index;
    s_state.last_save_ok = true;
    snprintf(s_state.last_saved_path, sizeof(s_state.last_saved_path), "%s", path);
    portEXIT_CRITICAL(&s_trace_mux);

    if (out_path && out_path_len > 0) {
        snprintf(out_path, out_path_len, "%s", path);
    }
    if (out_log_index) {
        *out_log_index = log_index;
    }

    xSemaphoreGive(s_ctrl_mutex);
    return ESP_OK;
}

const char *usb_trace_event_name(usb_trace_event_type_t type)
{
    switch (type) {
    case USB_TRACE_EVENT_MSC_ATTACH:
        return "MSC_ATTACH";
    case USB_TRACE_EVENT_MSC_DETACH:
        return "MSC_DETACH";
    case USB_TRACE_EVENT_HOST_SEEN:
        return "HOST_SEEN";
    case USB_TRACE_EVENT_HOST_LOST:
        return "HOST_LOST";
    case USB_TRACE_EVENT_READ10:
        return "READ10";
    case USB_TRACE_EVENT_WRITE10:
        return "WRITE10";
    case USB_TRACE_EVENT_FLUSH:
        return "FLUSH";
    case USB_TRACE_EVENT_START_STOP:
        return "START_STOP";
    case USB_TRACE_EVENT_TEST_UNIT_READY:
        return "TEST_UNIT_READY";
    case USB_TRACE_EVENT_INQUIRY:
        return "INQUIRY";
    case USB_TRACE_EVENT_READ_CAPACITY:
        return "READ_CAPACITY";
    case USB_TRACE_EVENT_MODE_SENSE:
        return "MODE_SENSE";
    case USB_TRACE_EVENT_PREVENT_ALLOW_MEDIUM_REMOVAL:
        return "PREVENT_ALLOW_MEDIUM_REMOVAL";
    case USB_TRACE_EVENT_SYNCHRONIZE_CACHE:
        return "SYNCHRONIZE_CACHE";
    case USB_TRACE_EVENT_OTHER_SCSI:
        return "OTHER_SCSI";
    default:
        return "UNKNOWN";
    }
}

const char *usb_trace_opcode_name(uint8_t opcode)
{
    switch (opcode) {
    case 0x00:
        return "TEST_UNIT_READY";
    case 0x12:
        return "INQUIRY";
    case 0x1A:
        return "MODE_SENSE_6";
    case 0x1B:
        return "START_STOP_UNIT";
    case 0x1E:
        return "PREVENT_ALLOW_MEDIUM_REMOVAL";
    case 0x25:
        return "READ_CAPACITY";
    case 0x28:
        return "READ10";
    case 0x2A:
        return "WRITE10";
    case 0x35:
        return "SYNCHRONIZE_CACHE";
    case 0x5A:
        return "MODE_SENSE_10";
    default:
        return "UNKNOWN";
    }
}

const char *usb_trace_result_name(usb_trace_result_t result)
{
    switch (result) {
    case USB_TRACE_RESULT_OK:
        return "OK";
    case USB_TRACE_RESULT_ERROR:
        return "ERROR";
    default:
        return "N/A";
    }
}
