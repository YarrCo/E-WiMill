#include "web_fs.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <utime.h>

#include "cJSON.h"
#include "config_store.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "file_queue.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"

#include "msc.h"
#include "sdcard.h"
#include "usb_trace.h"

#define TAG "WEBFS"
#ifndef WEBFS_METRICS
#define WEBFS_METRICS 0
#endif
#define DOWNLOAD_BUF_SIZE (32 * 1024)
#define DOWNLOAD_BUF_FALLBACK (16 * 1024)
#define UPLOAD_RECV_BUF_SIZE (8 * 1024)
#define UPLOAD_HEADER_SIZE 16384
#define UPLOAD_TAIL_SIZE 128
#define UPLOAD_WORK_SIZE (UPLOAD_RECV_BUF_SIZE + UPLOAD_TAIL_SIZE)
#define UPLOAD_RINGBUF_SIZE_DEFAULT (128 * 1024)
#define UPLOAD_RINGBUF_SIZE_FALLBACK (64 * 1024)
#define UPLOAD_RINGBUF_SIZE_MIN (32 * 1024)
#define UPLOAD_LOG_INTERVAL_US 1000000
#define UPLOAD_IDLE_TIMEOUT_US (8 * 1000000ULL)
#define UPLOAD_WRITER_STACK 8192
#define UPLOAD_WRITER_PRIO 5
#define MAX_QUERY_LEN 512
#define MAX_PATH_LEN 256
#define MAX_NAME_LEN 128
#define MAX_BODY_LEN 512

static SemaphoreHandle_t s_fileop_mutex = NULL;
static char s_upload_header[UPLOAD_HEADER_SIZE];
static uint8_t s_upload_recv_fallback[UPLOAD_RECV_BUF_SIZE];
static uint8_t s_upload_work_fallback[UPLOAD_WORK_SIZE];
static char s_upload_tail[UPLOAD_TAIL_SIZE];
static char s_upload_file_buf[32 * 1024];
static file_queue_item_t s_queue_items_buf[FILE_QUEUE_ITEMS_MAX];
static file_queue_fs_item_t s_fs_items_buf[FILE_QUEUE_ITEMS_MAX];

static bool read_body(httpd_req_t *req, char *buf, size_t buf_len);
static bool json_get_string(const char *body, const char *key, char *out, size_t out_len);

static esp_err_t register_uri_checked(httpd_handle_t server, const httpd_uri_t *uri)
{
    esp_err_t err = httpd_register_uri_handler(server, uri);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "register uri failed: %s (%s)", uri ? uri->uri : "<null>", esp_err_to_name(err));
    }
    return err;
}

typedef struct
{
    RingbufHandle_t rb;
    SemaphoreHandle_t done_sem;
    FILE *fp;
    volatile bool input_done;
    esp_err_t result;
    portMUX_TYPE mux;
    uint64_t bytes_received;
    uint64_t bytes_written;
    uint64_t recv_time_us;
    uint64_t write_time_us;
    uint32_t max_write_chunk;
    uint32_t max_recv_chunk;
    int64_t start_us;
    int64_t last_log_us;
} upload_ctx_t;

static uint8_t *upload_alloc_buf(size_t size, uint8_t *fallback, bool *used_fallback)
{
    uint8_t *buf = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf)
    {
        buf = fallback;
        if (used_fallback)
        {
            *used_fallback = true;
        }
        return buf;
    }
    if (used_fallback)
    {
        *used_fallback = false;
    }
    return buf;
}

static void upload_free_buf(uint8_t *buf, bool used_fallback)
{
    if (buf && !used_fallback)
    {
        heap_caps_free(buf);
    }
}

static void log_upload_heap(const char *stage)
{
    size_t spiram_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t spiram_largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    size_t internal_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    size_t internal_largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);

    ESP_LOGW(TAG,
             "UPLOAD heap stage=%s spiram_free=%u spiram_largest=%u internal_free=%u internal_largest=%u",
             stage ? stage : "?",
             (unsigned)spiram_free,
             (unsigned)spiram_largest,
             (unsigned)internal_free,
             (unsigned)internal_largest);
}

static RingbufHandle_t upload_ringbuf_create(size_t *out_size)
{
    RingbufHandle_t rb = xRingbufferCreateWithCaps(UPLOAD_RINGBUF_SIZE_DEFAULT,
                                                   RINGBUF_TYPE_BYTEBUF,
                                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (rb)
    {
        if (out_size)
        {
            *out_size = UPLOAD_RINGBUF_SIZE_DEFAULT;
        }
        return rb;
    }
    rb = xRingbufferCreateWithCaps(UPLOAD_RINGBUF_SIZE_FALLBACK,
                                   RINGBUF_TYPE_BYTEBUF,
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (rb)
    {
        if (out_size)
        {
            *out_size = UPLOAD_RINGBUF_SIZE_FALLBACK;
        }
        return rb;
    }
    rb = xRingbufferCreateWithCaps(UPLOAD_RINGBUF_SIZE_MIN,
                                   RINGBUF_TYPE_BYTEBUF,
                                   MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (rb)
    {
        if (out_size)
        {
            *out_size = UPLOAD_RINGBUF_SIZE_MIN;
        }
        return rb;
    }
    rb = xRingbufferCreate(UPLOAD_RINGBUF_SIZE_MIN, RINGBUF_TYPE_BYTEBUF);
    if (out_size)
    {
        *out_size = rb ? UPLOAD_RINGBUF_SIZE_MIN : 0;
    }
    return rb;
}

static void upload_stats_add_recv(upload_ctx_t *ctx, uint32_t bytes, uint64_t dur_us)
{
    portENTER_CRITICAL(&ctx->mux);
    ctx->bytes_received += bytes;
    ctx->recv_time_us += dur_us;
    if (bytes > ctx->max_recv_chunk)
    {
        ctx->max_recv_chunk = bytes;
    }
    portEXIT_CRITICAL(&ctx->mux);
}

static void upload_stats_add_write(upload_ctx_t *ctx, uint32_t bytes, uint64_t dur_us)
{
    portENTER_CRITICAL(&ctx->mux);
    ctx->bytes_written += bytes;
    ctx->write_time_us += dur_us;
    if (bytes > ctx->max_write_chunk)
    {
        ctx->max_write_chunk = bytes;
    }
    portEXIT_CRITICAL(&ctx->mux);
}

static void upload_stats_log(upload_ctx_t *ctx, int64_t now_us, bool final)
{
    uint64_t recv_bytes;
    uint64_t write_bytes;
    uint64_t recv_us;
    uint64_t write_us;
    uint32_t max_write;
    int64_t start_us;
    int64_t last_log;

    portENTER_CRITICAL(&ctx->mux);
    recv_bytes = ctx->bytes_received;
    write_bytes = ctx->bytes_written;
    recv_us = ctx->recv_time_us;
    write_us = ctx->write_time_us;
    max_write = ctx->max_write_chunk;
    start_us = ctx->start_us;
    last_log = ctx->last_log_us;
    if (final || (now_us - last_log) >= UPLOAD_LOG_INTERVAL_US)
    {
        ctx->last_log_us = now_us;
    }
    else
    {
        portEXIT_CRITICAL(&ctx->mux);
        return;
    }
    portEXIT_CRITICAL(&ctx->mux);

    double elapsed_s = (double)(now_us - start_us) / 1e6;
    double avg_kbps = elapsed_s > 0.0 ? (double)write_bytes / 1024.0 / elapsed_s : 0.0;
    double recv_ms = (double)recv_us / 1000.0;
    double write_ms = (double)write_us / 1000.0;

    ESP_LOGI(TAG, "UPLOAD%s recv=%llu write=%llu avg=%.1f KB/s max_write=%u recv_ms=%.1f write_ms=%.1f",
             final ? "_DONE" : "",
             (unsigned long long)recv_bytes,
             (unsigned long long)write_bytes,
             avg_kbps,
             max_write,
             recv_ms,
             write_ms);
}

static void upload_writer_task(void *arg)
{
    upload_ctx_t *ctx = (upload_ctx_t *)arg;
    while (true)
    {
        size_t item_size = 0;
        uint8_t *item = (uint8_t *)xRingbufferReceive(ctx->rb, &item_size, pdMS_TO_TICKS(200));
        if (!item)
        {
            if (ctx->input_done)
            {
                break;
            }
            continue;
        }
        int64_t t0 = esp_timer_get_time();
        size_t written = fwrite(item, 1, item_size, ctx->fp);
        int64_t t1 = esp_timer_get_time();
        vRingbufferReturnItem(ctx->rb, item);
        if (written != item_size)
        {
            ctx->result = ESP_FAIL;
            break;
        }
        upload_stats_add_write(ctx, (uint32_t)written, (uint64_t)(t1 - t0));
    }
    if (ctx->result == ESP_OK)
    {
        fflush(ctx->fp);
        fsync(fileno(ctx->fp));
    }
    fclose(ctx->fp);
    ctx->fp = NULL;
    xSemaphoreGive(ctx->done_sem);
    vTaskDelete(NULL);
}

static bool upload_ringbuf_send(upload_ctx_t *ctx, const uint8_t *data, size_t len)
{
    if (len == 0)
    {
        return true;
    }
    if (xRingbufferSend(ctx->rb, data, len, portMAX_DELAY) != pdTRUE)
    {
        ctx->result = ESP_FAIL;
        return false;
    }
    return true;
}

static bool upload_ctx_start(upload_ctx_t *ctx, FILE *fp, size_t *rb_size_out)
{
    ctx->fp = fp;
    ctx->result = ESP_OK;
    ctx->done_sem = xSemaphoreCreateBinary();
    if (!ctx->done_sem)
    {
        log_upload_heap("done_sem");
        return false;
    }
    ctx->rb = upload_ringbuf_create(rb_size_out);
    if (!ctx->rb)
    {
        log_upload_heap("ringbuf");
        vSemaphoreDelete(ctx->done_sem);
        ctx->done_sem = NULL;
        return false;
    }
    if (xTaskCreate(upload_writer_task, "upload_writer", UPLOAD_WRITER_STACK, ctx,
                    UPLOAD_WRITER_PRIO, NULL) != pdPASS)
    {
        log_upload_heap("writer_task");
        vRingbufferDelete(ctx->rb);
        vSemaphoreDelete(ctx->done_sem);
        ctx->rb = NULL;
        ctx->done_sem = NULL;
        return false;
    }
    return true;
}

static esp_err_t upload_ctx_finish(upload_ctx_t *ctx)
{
    ctx->input_done = true;
    if (ctx->done_sem)
    {
        xSemaphoreTake(ctx->done_sem, portMAX_DELAY);
        vSemaphoreDelete(ctx->done_sem);
        ctx->done_sem = NULL;
    }
    if (ctx->rb)
    {
        vRingbufferDelete(ctx->rb);
        ctx->rb = NULL;
    }
    return ctx->result;
}

static void send_json_error(httpd_req_t *req, const char *status, const char *json)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t send_cjson_response(httpd_req_t *req, cJSON *root)
{
    char *json = NULL;
    if (!req || !root) {
        if (root) {
            cJSON_Delete(root);
        }
        return ESP_ERR_INVALID_ARG;
    }

    json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json) {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM\"}");
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    cJSON_free(json);
    return ESP_OK;
}

static esp_err_t http_usb_trace_get(httpd_req_t *req)
{
    usb_trace_snapshot_t snapshot;
    usb_trace_snapshot(&snapshot);

    cJSON *root = cJSON_CreateObject();
    cJSON *recent = NULL;
    if (!root) {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM\"}");
        return ESP_OK;
    }

    cJSON_AddBoolToObject(root, "initialized", snapshot.initialized);
    cJSON_AddBoolToObject(root, "logging_enabled", snapshot.logging_enabled);
    cJSON_AddBoolToObject(root, "session_active", snapshot.session_active);
    cJSON_AddBoolToObject(root, "usb_attached", snapshot.usb_attached);
    cJSON_AddBoolToObject(root, "host_connected", snapshot.host_connected);
    cJSON_AddBoolToObject(root, "host_idle", snapshot.host_idle);
    cJSON_AddBoolToObject(root, "media_active", snapshot.media_active);
    cJSON_AddBoolToObject(root, "can_save_snapshot", snapshot.can_save_snapshot);
    cJSON_AddBoolToObject(root, "can_clear", snapshot.can_clear);
    cJSON_AddBoolToObject(root, "last_save_ok", snapshot.last_save_ok);
    cJSON_AddStringToObject(root, "logging_mode", usb_trace_mode_name(snapshot.mode));
    cJSON_AddNumberToObject(root, "compact_interval_ms", snapshot.compact_interval_ms);
    cJSON_AddStringToObject(root, "link_state", snapshot.usb_attached ? "ATTACHED" : "DETACHED");
    cJSON_AddStringToObject(root, "host_state", snapshot.host_connected ? (snapshot.host_idle ? "HOST IDLE" : "HOST CONNECTED") : "HOST LOST");
    cJSON_AddStringToObject(root, "media_state", snapshot.media_active ? "MEDIA ACTIVE" : "MEDIA IDLE");
    cJSON_AddNumberToObject(root, "buffer_bytes", snapshot.buffer_bytes);
    cJSON_AddNumberToObject(root, "entry_capacity", snapshot.entry_capacity);
    cJSON_AddNumberToObject(root, "entries_stored", snapshot.entries_stored);
    cJSON_AddNumberToObject(root, "total_events", snapshot.total_events);
    cJSON_AddNumberToObject(root, "lost_events", snapshot.lost_events);
    cJSON_AddNumberToObject(root, "session_duration_ms", snapshot.session_duration_ms);
    cJSON_AddNumberToObject(root, "first_activity_ms", snapshot.first_activity_ms);
    cJSON_AddNumberToObject(root, "last_activity_ms", snapshot.last_activity_ms);
    cJSON_AddNumberToObject(root, "last_read_ms", snapshot.last_read_ms);
    cJSON_AddNumberToObject(root, "last_write_ms", snapshot.last_write_ms);
    cJSON_AddNumberToObject(root, "last_flush_ms", snapshot.last_flush_ms);
    cJSON_AddNumberToObject(root, "last_scsi_ms", snapshot.last_scsi_ms);
    cJSON_AddNumberToObject(root, "max_idle_gap_ms", snapshot.max_idle_gap_ms);
    cJSON_AddNumberToObject(root, "max_burst_events", snapshot.max_burst_events);
    cJSON_AddNumberToObject(root, "read10_count", snapshot.read10_count);
    cJSON_AddNumberToObject(root, "write10_count", snapshot.write10_count);
    cJSON_AddNumberToObject(root, "flush_count", snapshot.flush_count);
    cJSON_AddNumberToObject(root, "other_scsi_count", snapshot.other_scsi_count);
    cJSON_AddNumberToObject(root, "error_count", snapshot.error_count);
    cJSON_AddNumberToObject(root, "bytes_read", (double)snapshot.bytes_read);
    cJSON_AddNumberToObject(root, "bytes_written", (double)snapshot.bytes_written);
    cJSON_AddNumberToObject(root, "last_saved_log_index", snapshot.last_saved_log_index);
    cJSON_AddStringToObject(root, "last_saved_path", snapshot.last_saved_path);

    recent = cJSON_AddArrayToObject(root, "recent");
    if (!recent) {
        cJSON_Delete(root);
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM\"}");
        return ESP_OK;
    }

    for (size_t i = 0; i < snapshot.recent_count; ++i) {
        const usb_trace_entry_t *entry = &snapshot.recent[i];
        cJSON *item = cJSON_CreateObject();
        if (!item) {
            cJSON_Delete(root);
            send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM\"}");
            return ESP_OK;
        }
        cJSON_AddNumberToObject(item, "seq", entry->seq);
        cJSON_AddNumberToObject(item, "t_ms", entry->t_ms);
        cJSON_AddNumberToObject(item, "duration_ms", entry->duration_ms);
        cJSON_AddStringToObject(item, "type", usb_trace_event_name((usb_trace_event_type_t)entry->type));
        cJSON_AddStringToObject(item, "opcode_name", usb_trace_opcode_name(entry->opcode));
        cJSON_AddNumberToObject(item, "opcode", entry->opcode);
        cJSON_AddNumberToObject(item, "lba_first", entry->lba_first);
        cJSON_AddNumberToObject(item, "lba_last", entry->lba_last);
        cJSON_AddNumberToObject(item, "lba_min", entry->lba_min);
        cJSON_AddNumberToObject(item, "lba_max", entry->lba_max);
        cJSON_AddNumberToObject(item, "blocks", entry->blocks);
        cJSON_AddNumberToObject(item, "bytes", entry->bytes);
        cJSON_AddNumberToObject(item, "sample_count", entry->sample_count);
        cJSON_AddNumberToObject(item, "max_blocks", entry->max_blocks);
        cJSON_AddNumberToObject(item, "offset", entry->offset);
        cJSON_AddBoolToObject(item, "compact", (entry->flags & USB_TRACE_ENTRY_FLAG_COMPACT) != 0);
        cJSON_AddStringToObject(item, "result", usb_trace_result_name((usb_trace_result_t)entry->result));
        cJSON_AddNumberToObject(item, "error_code", entry->error_code);
        cJSON_AddItemToArray(recent, item);
    }

    return send_cjson_response(req, root);
}

static esp_err_t http_usb_trace_clear(httpd_req_t *req)
{
    usb_trace_clear();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t http_usb_trace_save(httpd_req_t *req)
{
    if (web_fs_is_busy()) {
        send_json_error(req, "423 Locked", "{\"error\":\"FILEOP_IN_PROGRESS\"}");
        return ESP_OK;
    }

    char path[96];
    uint32_t log_index = 0;
    esp_err_t err = usb_trace_save_to_sd(path, sizeof(path), &log_index);
    if (err != ESP_OK) {
        send_json_error(req, "409 Conflict", "{\"error\":\"SNAPSHOT_UNAVAILABLE\"}");
        return ESP_OK;
    }

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM\"}");
        return ESP_OK;
    }
    cJSON_AddBoolToObject(root, "ok", true);
    cJSON_AddNumberToObject(root, "log_index", log_index);
    cJSON_AddStringToObject(root, "path", path);
    return send_cjson_response(req, root);
}

static esp_err_t http_usb_trace_config(httpd_req_t *req)
{
    char body[MAX_BODY_LEN];
    char mode_raw[32];
    char interval_raw[32];
    usb_trace_mode_t mode = USB_TRACE_MODE_COMPACT;
    uint32_t interval_ms = 0;

    if (!read_body(req, body, sizeof(body))) {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_BODY\"}");
        return ESP_OK;
    }
    if (!json_get_string(body, "mode", mode_raw, sizeof(mode_raw))) {
        send_json_error(req, "400 Bad Request", "{\"error\":\"MODE_REQUIRED\"}");
        return ESP_OK;
    }
    if (!json_get_string(body, "interval_ms", interval_raw, sizeof(interval_raw))) {
        send_json_error(req, "400 Bad Request", "{\"error\":\"INTERVAL_REQUIRED\"}");
        return ESP_OK;
    }

    for (size_t i = 0; mode_raw[i] != '\0'; ++i) {
        mode_raw[i] = (char)toupper((unsigned char)mode_raw[i]);
    }

    if (strcmp(mode_raw, "OFF") == 0) {
        mode = USB_TRACE_MODE_OFF;
    } else if (strcmp(mode_raw, "FULL") == 0) {
        mode = USB_TRACE_MODE_FULL;
    } else if (strcmp(mode_raw, "COMPACT") == 0) {
        mode = USB_TRACE_MODE_COMPACT;
    } else {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_MODE\"}");
        return ESP_OK;
    }

    interval_ms = (uint32_t)strtoul(interval_raw, NULL, 10);
    if (usb_trace_configure(mode, interval_ms) != ESP_OK) {
        send_json_error(req, "400 Bad Request", "{\"error\":\"CONFIG_FAIL\"}");
        return ESP_OK;
    }

    {
        wimill_config_t cfg;
        if (config_load(&cfg) == ESP_OK) {
            cfg.usb_trace_mode = (uint8_t)mode;
            cfg.usb_trace_interval_ms = interval_ms;
            if (config_save(&cfg) != ESP_OK) {
                send_json_error(req, "500 Internal Server Error", "{\"error\":\"SAVE_FAIL\"}");
                return ESP_OK;
            }
        }
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static char *find_seq(const char *buf, size_t len, const char *seq, size_t seq_len)
{
    if (!buf || !seq || seq_len == 0 || len < seq_len)
    {
        return NULL;
    }
    for (size_t i = 0; i + seq_len <= len; ++i)
    {
        if (memcmp(buf + i, seq, seq_len) == 0)
        {
            return (char *)(buf + i);
        }
    }
    return NULL;
}

static char *find_header_end(const char *buf, size_t len, size_t *mark_len)
{
    char *pos = find_seq(buf, len, "\r\n\r\n", 4);
    if (pos)
    {
        if (mark_len)
        {
            *mark_len = 4;
        }
        return pos;
    }
    pos = find_seq(buf, len, "\n\n", 2);
    if (pos && mark_len)
    {
        *mark_len = 2;
    }
    return pos;
}

static bool fs_gate(httpd_req_t *req)
{
    if (msc_get_state() == MSC_STATE_USB_ATTACHED)
    {
        send_json_error(req, "423 Locked", "{\"error\":\"BUSY\",\"mode\":\"ATTACHED\"}");
        return false;
    }
    if (!sdcard_is_mounted())
    {
        send_json_error(req, "409 Conflict", "{\"error\":\"NOT_MOUNTED\"}");
        return false;
    }
    return true;
}

static bool fileop_try_lock(httpd_req_t *req)
{
    if (!s_fileop_mutex)
    {
        s_fileop_mutex = xSemaphoreCreateMutex();
        if (!s_fileop_mutex)
        {
            send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM\"}");
            return false;
        }
    }
    if (xSemaphoreTake(s_fileop_mutex, 0) != pdTRUE)
    {
        send_json_error(req, "423 Locked", "{\"error\":\"FILEOP_IN_PROGRESS\"}");
        return false;
    }
    return true;
}

static esp_err_t ensure_fileop_mutex(void)
{
    if (!s_fileop_mutex)
    {
        s_fileop_mutex = xSemaphoreCreateMutex();
        if (!s_fileop_mutex)
        {
            return ESP_ERR_NO_MEM;
        }
    }
    return ESP_OK;
}

static bool fileop_try_lock_noresp(void)
{
    if (ensure_fileop_mutex() != ESP_OK)
    {
        return false;
    }
    return xSemaphoreTake(s_fileop_mutex, 0) == pdTRUE;
}

static void fileop_unlock(void)
{
    if (s_fileop_mutex)
    {
        xSemaphoreGive(s_fileop_mutex);
    }
}

bool web_fs_is_busy(void)
{
    if (!s_fileop_mutex)
    {
        return false;
    }
    if (xSemaphoreTake(s_fileop_mutex, 0) == pdTRUE)
    {
        xSemaphoreGive(s_fileop_mutex);
        return false;
    }
    return true;
}

esp_err_t web_fs_detach_sync_attach(uint32_t *out_synced, uint32_t *out_failed)
{
    esp_err_t err = ESP_OK;

    if (out_synced)
    {
        *out_synced = 0;
    }
    if (out_failed)
    {
        *out_failed = 0;
    }
    if (!fileop_try_lock_noresp())
    {
        return ESP_ERR_INVALID_STATE;
    }

    if (msc_get_state() == MSC_STATE_USB_ATTACHED)
    {
        err = msc_detach();
        if (err != ESP_OK)
        {
            fileop_unlock();
            return err;
        }
    }
    else if (!sdcard_is_mounted())
    {
        sdcard_set_mode(SDCARD_MODE_APP);
        err = sdcard_mount();
        if (err != ESP_OK)
        {
            fileop_unlock();
            return err;
        }
    }

    err = file_queue_sync_to_sd(out_synced, out_failed);
    if (err == ESP_OK)
    {
        err = msc_attach();
    }

    fileop_unlock();
    return err;
}

static void url_decode(char *dst, size_t dst_len, const char *src)
{
    size_t di = 0;
    size_t si = 0;
    while (src[si] && di + 1 < dst_len)
    {
        char ch = src[si];
        if (ch == '%' && isxdigit((unsigned char)src[si + 1]) && isxdigit((unsigned char)src[si + 2]))
        {
            char hex[3] = {src[si + 1], src[si + 2], '\0'};
            dst[di++] = (char)strtol(hex, NULL, 16);
            si += 3;
        }
        else if (ch == '+')
        {
            dst[di++] = ' ';
            si++;
        }
        else
        {
            dst[di++] = ch;
            si++;
        }
    }
    dst[di] = '\0';
}

static bool normalize_path(const char *input, char *out, size_t out_len)
{
    if (!out || out_len < 2)
    {
        return false;
    }
    if (!input || input[0] == '\0')
    {
        strncpy(out, "/", out_len);
        return true;
    }

    char tmp[MAX_PATH_LEN];
    if (input[0] == '/')
    {
        strncpy(tmp, input, sizeof(tmp));
        tmp[sizeof(tmp) - 1] = '\0';
    }
    else
    {
        snprintf(tmp, sizeof(tmp), "/%s", input);
    }

    size_t di = 0;
    out[di++] = '/';
    const char *p = tmp;
    if (*p == '/')
    {
        p++;
    }
    while (*p)
    {
        const char *seg = p;
        while (*p && *p != '/')
        {
            p++;
        }
        size_t seg_len = (size_t)(p - seg);
        if (seg_len == 0)
        {
            if (*p == '/')
            {
                p++;
            }
            continue;
        }
        if (seg_len == 1 && seg[0] == '.')
        {
            if (*p == '/')
            {
                p++;
            }
            continue;
        }
        if (seg_len == 2 && seg[0] == '.' && seg[1] == '.')
        {
            return false;
        }
        if (di + seg_len + 1 >= out_len)
        {
            return false;
        }
        if (di > 1)
        {
            out[di++] = '/';
        }
        memcpy(out + di, seg, seg_len);
        di += seg_len;
        if (*p == '/')
        {
            p++;
        }
    }
    out[di] = '\0';
    if (di == 0)
    {
        strncpy(out, "/", out_len);
    }
    return true;
}

static bool sanitize_name(const char *input, char *out, size_t out_len)
{
    if (!input || input[0] == '\0' || !out || out_len == 0)
    {
        return false;
    }
    size_t di = 0;
    for (size_t si = 0; input[si] && di + 1 < out_len; ++si)
    {
        unsigned char ch = (unsigned char)input[si];
        if (ch < 32 || ch == '/' || ch == '\\')
        {
            return false;
        }
        out[di++] = (char)ch;
    }
    out[di] = '\0';
    if (strcmp(out, ".") == 0 || strcmp(out, "..") == 0)
    {
        return false;
    }
    return di > 0;
}

static void json_escape(char *dst, size_t dst_len, const char *src)
{
    size_t di = 0;
    if (!dst || dst_len == 0)
    {
        return;
    }
    if (!src)
    {
        dst[0] = '\0';
        return;
    }
    for (size_t si = 0; src[si] != '\0' && di + 1 < dst_len; ++si)
    {
        unsigned char ch = (unsigned char)src[si];
        if (ch < 32)
        {
            continue;
        }
        if (ch == '"' || ch == '\\')
        {
            dst[di++] = '_';
            continue;
        }
        dst[di++] = (char)ch;
    }
    dst[di] = '\0';
}

static bool build_fs_path(const char *rel_path, char *out, size_t out_len)
{
    const char *mount = sdcard_mount_point();
    if (!mount || !out || out_len == 0)
    {
        return false;
    }
    size_t mount_len = strlen(mount);
    size_t rel_len = strlen(rel_path);
    size_t needed = 0;
    if (strcmp(rel_path, "/") == 0)
    {
        needed = mount_len + 1;
        if (needed > out_len)
        {
            return false;
        }
        memcpy(out, mount, mount_len);
        out[mount_len] = '\0';
        return true;
    }
    needed = mount_len + rel_len + 1;
    if (needed > out_len)
    {
        return false;
    }
    memcpy(out, mount, mount_len);
    memcpy(out + mount_len, rel_path, rel_len);
    out[mount_len + rel_len] = '\0';
    return true;
}

static bool build_rel_child(const char *base, const char *name, char *out, size_t out_len)
{
    if (!base || !name || !out || out_len == 0)
    {
        return false;
    }
    size_t base_len = strlen(base);
    size_t name_len = strlen(name);
    bool is_root = (strcmp(base, "/") == 0);
    size_t needed = (is_root ? 1 + name_len : base_len + 1 + name_len) + 1;
    if (needed > out_len)
    {
        return false;
    }
    if (is_root)
    {
        out[0] = '/';
        memcpy(out + 1, name, name_len);
        out[1 + name_len] = '\0';
        return true;
    }
    memcpy(out, base, base_len);
    out[base_len] = '/';
    memcpy(out + base_len + 1, name, name_len);
    out[base_len + 1 + name_len] = '\0';
    return true;
}

static bool build_suffix_path(const char *path, const char *suffix, char *out, size_t out_len)
{
    if (!path || !suffix || !out || out_len == 0)
    {
        return false;
    }
    size_t path_len = strlen(path);
    size_t suffix_len = strlen(suffix);
    size_t needed = path_len + suffix_len + 1;
    if (needed > out_len)
    {
        return false;
    }
    memcpy(out, path, path_len);
    memcpy(out + path_len, suffix, suffix_len);
    out[path_len + suffix_len] = '\0';
    return true;
}

static esp_err_t replace_file_from_temp(const char *tmp_path, const char *full_path, bool target_exists)
{
    char bak_path[MAX_PATH_LEN] = {0};
    bool backup_made = false;

    if (!tmp_path || !full_path)
    {
        return ESP_ERR_INVALID_ARG;
    }
    if (target_exists)
    {
        if (!build_suffix_path(full_path, ".bak", bak_path, sizeof(bak_path)))
        {
            return ESP_ERR_INVALID_SIZE;
        }
        unlink(bak_path);
        if (rename(full_path, bak_path) != 0)
        {
            return ESP_FAIL;
        }
        backup_made = true;
    }
    if (rename(tmp_path, full_path) != 0)
    {
        if (backup_made)
        {
            rename(bak_path, full_path);
        }
        return ESP_FAIL;
    }
    if (backup_made)
    {
        unlink(bak_path);
    }
    return ESP_OK;
}

static char *download_alloc_buf(size_t *out_size)
{
    char *buf = heap_caps_malloc(DOWNLOAD_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf)
    {
        *out_size = DOWNLOAD_BUF_SIZE;
        return buf;
    }
    buf = heap_caps_malloc(DOWNLOAD_BUF_FALLBACK, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf)
    {
        *out_size = DOWNLOAD_BUF_FALLBACK;
        return buf;
    }
    buf = heap_caps_malloc(DOWNLOAD_BUF_FALLBACK, MALLOC_CAP_8BIT);
    if (buf)
    {
        *out_size = DOWNLOAD_BUF_FALLBACK;
        return buf;
    }
    *out_size = 0;
    return NULL;
}

static bool get_query_path(httpd_req_t *req, char *out, size_t out_len)
{
    char query[MAX_QUERY_LEN] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
    {
        strncpy(out, "/", out_len);
        out[out_len - 1] = '\0';
        return true;
    }
    char raw[MAX_PATH_LEN] = {0};
    if (httpd_query_key_value(query, "path", raw, sizeof(raw)) != ESP_OK)
    {
        strncpy(out, "/", out_len);
        out[out_len - 1] = '\0';
        return true;
    }
    char decoded[MAX_PATH_LEN];
    url_decode(decoded, sizeof(decoded), raw);
    return normalize_path(decoded, out, out_len);
}

static bool get_query_flag(httpd_req_t *req, const char *key)
{
    char query[MAX_QUERY_LEN] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
    {
        return false;
    }
    char val[8] = {0};
    if (httpd_query_key_value(query, key, val, sizeof(val)) != ESP_OK)
    {
        return false;
    }
    for (size_t i = 0; val[i] && i < sizeof(val); ++i)
    {
        val[i] = (char)tolower((unsigned char)val[i]);
    }
    return (strcmp(val, "1") == 0 || strcmp(val, "true") == 0 || strcmp(val, "yes") == 0 || strcmp(val, "on") == 0);
}

static bool get_query_value(httpd_req_t *req, const char *key, char *out, size_t out_len)
{
    char query[MAX_QUERY_LEN] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
    {
        return false;
    }
    char raw[MAX_QUERY_LEN] = {0};
    if (httpd_query_key_value(query, key, raw, sizeof(raw)) != ESP_OK)
    {
        return false;
    }
    char decoded[MAX_QUERY_LEN];
    url_decode(decoded, sizeof(decoded), raw);
    if (decoded[0] == '\0')
    {
        return false;
    }
    if (strlen(decoded) + 1 > out_len)
    {
        return false;
    }
    strncpy(out, decoded, out_len);
    out[out_len - 1] = '\0';
    return true;
}

static bool get_query_u64(httpd_req_t *req, const char *key, uint64_t *out)
{
    char query[MAX_QUERY_LEN] = {0};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK)
    {
        return false;
    }
    char raw[32] = {0};
    if (httpd_query_key_value(query, key, raw, sizeof(raw)) != ESP_OK)
    {
        return false;
    }
    char decoded[32];
    url_decode(decoded, sizeof(decoded), raw);
    if (decoded[0] == '\0')
    {
        return false;
    }
    char *end = NULL;
    unsigned long long val = strtoull(decoded, &end, 10);
    if (end == decoded || (end && *end != '\0'))
    {
        return false;
    }
    *out = (uint64_t)val;
    return true;
}

static void apply_mtime_if_needed(const char *path, uint64_t mtime_ms)
{
    if (!path || mtime_ms == 0)
    {
        return;
    }
    time_t t = (time_t)(mtime_ms / 1000ULL);
    struct utimbuf tb = {
        .actime = t,
        .modtime = t,
    };
    if (utime(path, &tb) != 0)
    {
        ESP_LOGW(TAG, "utime failed for %s", path);
    }
}

static bool read_body(httpd_req_t *req, char *buf, size_t buf_len)
{
    int total = req->content_len;
    if (total <= 0 || (size_t)total >= buf_len)
    {
        return false;
    }
    int received = 0;
    while (received < total)
    {
        int r = httpd_req_recv(req, buf + received, total - received);
        if (r == HTTPD_SOCK_ERR_TIMEOUT)
        {
            continue;
        }
        if (r <= 0)
        {
            return false;
        }
        received += r;
    }
    buf[received] = '\0';
    return true;
}

static bool json_get_string(const char *body, const char *key, char *out, size_t out_len)
{
    char pattern[32];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    const char *p = strstr(body, pattern);
    if (!p)
    {
        return false;
    }
    p += strlen(pattern);
    while (*p && *p != ':')
    {
        p++;
    }
    if (*p != ':')
    {
        return false;
    }
    p++;
    while (*p && isspace((unsigned char)*p))
    {
        p++;
    }
    if (*p == '"')
    {
        p++;
        const char *end = strchr(p, '"');
        if (!end)
        {
            return false;
        }
        size_t len = (size_t)(end - p);
        if (len + 1 > out_len)
        {
            return false;
        }
        memcpy(out, p, len);
        out[len] = '\0';
        return true;
    }
    const char *end = p;
    while (*end && *end != ',' && *end != '}')
    {
        end++;
    }
    size_t len = (size_t)(end - p);
    while (len > 0 && isspace((unsigned char)p[len - 1]))
    {
        len--;
    }
    if (len + 1 > out_len)
    {
        return false;
    }
    memcpy(out, p, len);
    out[len] = '\0';
    return true;
}

static void drain_body(httpd_req_t *req)
{
    char buf[128];
    int remaining = req->content_len;
    while (remaining > 0)
    {
        int r = httpd_req_recv(req, buf, remaining > (int)sizeof(buf) ? (int)sizeof(buf) : remaining);
        if (r == HTTPD_SOCK_ERR_TIMEOUT)
        {
            continue;
        }
        if (r <= 0)
        {
            break;
        }
        remaining -= r;
    }
}

static esp_err_t send_manifest_fs_list(httpd_req_t *req, const char *rel_path)
{
    bool complete = true;
    size_t count = file_queue_list_manifest_dir(rel_path, s_fs_items_buf, FILE_QUEUE_ITEMS_MAX, &complete);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr_chunk(req, "{\"path\":\"");
    httpd_resp_sendstr_chunk(req, rel_path);
    httpd_resp_sendstr_chunk(req, "\",\"cached\":true,\"complete\":");
    httpd_resp_sendstr_chunk(req, complete ? "true" : "false");
    httpd_resp_sendstr_chunk(req, ",\"items\":[");

    for (size_t i = 0; i < count && i < FILE_QUEUE_ITEMS_MAX; ++i)
    {
        const file_queue_fs_item_t *item = &s_fs_items_buf[i];
        char safe_name[MAX_NAME_LEN];
        char line[220];

        if (i > 0)
        {
            httpd_resp_sendstr_chunk(req, ",");
        }

        json_escape(safe_name, sizeof(safe_name), item->name);
        if (item->is_dir)
        {
            snprintf(line, sizeof(line), "{\"name\":\"%s\",\"type\":\"dir\",\"mtime\":%lld,\"recent\":false}",
                     safe_name, (long long)item->mtime);
        }
        else
        {
            snprintf(line, sizeof(line), "{\"name\":\"%s\",\"type\":\"file\",\"size\":%lu,\"mtime\":%lld,\"recent\":%s}",
                     safe_name, (unsigned long)item->size_bytes, (long long)item->mtime, item->recent ? "true" : "false");
        }
        httpd_resp_sendstr_chunk(req, line);
    }

    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static esp_err_t http_fs_list(httpd_req_t *req)
{
    char rel_path[MAX_PATH_LEN];
    if (!get_query_path(req, rel_path, sizeof(rel_path)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        return ESP_OK;
    }

    if (msc_get_state() == MSC_STATE_USB_ATTACHED)
    {
        return send_manifest_fs_list(req, rel_path);
    }

    if (!fs_gate(req))
    {
        return ESP_OK;
    }

    char full_path[MAX_PATH_LEN];
    if (!build_fs_path(rel_path, full_path, sizeof(full_path)))
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"PATH_FAIL\"}");
        return ESP_OK;
    }

    DIR *dir = opendir(full_path);
    if (!dir)
    {
        send_json_error(req, "404 Not Found", "{\"error\":\"NOT_FOUND\"}");
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr_chunk(req, "{\"path\":\"");
    httpd_resp_sendstr_chunk(req, rel_path);
    httpd_resp_sendstr_chunk(req, "\",\"items\":[");

    bool first = true;
    struct dirent *ent = NULL;
    while ((ent = readdir(dir)) != NULL)
    {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0)
        {
            continue;
        }
        char item_rel[MAX_PATH_LEN];
        if (!build_rel_child(rel_path, ent->d_name, item_rel, sizeof(item_rel)))
        {
            continue;
        }
        char item_full[MAX_PATH_LEN];
        if (!build_fs_path(item_rel, item_full, sizeof(item_full)))
        {
            continue;
        }
        struct stat st;
        if (stat(item_full, &st) != 0)
        {
            continue;
        }
        if (!first)
        {
            httpd_resp_sendstr_chunk(req, ",");
        }
        first = false;

        char safe_name[MAX_NAME_LEN];
        json_escape(safe_name, sizeof(safe_name), ent->d_name);
        if (S_ISDIR(st.st_mode))
        {
            char line[200];
            snprintf(line, sizeof(line), "{\"name\":\"%s\",\"type\":\"dir\",\"mtime\":%lld,\"recent\":false}",
                     safe_name, (long long)st.st_mtime);
            httpd_resp_sendstr_chunk(req, line);
        }
        else
        {
            char line[220];
            bool recent = file_queue_is_recent_sync_path(item_rel);
            snprintf(line, sizeof(line), "{\"name\":\"%s\",\"type\":\"file\",\"size\":%ld,\"mtime\":%lld,\"recent\":%s}",
                     safe_name, (long)st.st_size, (long long)st.st_mtime, recent ? "true" : "false");
            httpd_resp_sendstr_chunk(req, line);
        }
    }
    closedir(dir);
    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static bool extract_filename(const char *header, char *out, size_t out_len)
{
    const char *p = strstr(header, "filename=\"");
    if (!p)
    {
        return false;
    }
    p += strlen("filename=\"");
    const char *end = strchr(p, '"');
    if (!end)
    {
        return false;
    }
    size_t len = (size_t)(end - p);
    if (len + 1 > out_len)
    {
        return false;
    }
    memcpy(out, p, len);
    out[len] = '\0';
    return true;
}

static esp_err_t http_fs_upload(httpd_req_t *req)
{
    bool use_queue = msc_get_state() == MSC_STATE_USB_ATTACHED;
    if (!use_queue && !fs_gate(req))
    {
        drain_body(req);
        return ESP_OK;
    }
    if (!fileop_try_lock(req))
    {
        drain_body(req);
        return ESP_OK;
    }

    esp_err_t result = ESP_OK;
    upload_ctx_t ctx = {0};
    ctx.mux = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    ctx.start_us = esp_timer_get_time();
    ctx.last_log_us = ctx.start_us;
    FILE *fp = NULL;
    bool ctx_started = false;
    bool upload_ok = false;
    bool target_exists = false;

    bool recv_fallback = false;
    bool work_fallback = false;
    uint8_t *recv_buf = upload_alloc_buf(UPLOAD_RECV_BUF_SIZE, s_upload_recv_fallback, &recv_fallback);
    uint8_t *work_buf = upload_alloc_buf(UPLOAD_WORK_SIZE, s_upload_work_fallback, &work_fallback);
    if (!recv_buf || !work_buf)
    {
        log_upload_heap("multipart_buffers");
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM_BUFFERS\"}");
        goto cleanup;
    }

    char rel_dir[MAX_PATH_LEN];
    if (!get_query_path(req, rel_dir, sizeof(rel_dir)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        goto cleanup;
    }
    bool overwrite = get_query_flag(req, "overwrite");
    uint64_t mtime_ms = 0;
    get_query_u64(req, "mtime", &mtime_ms);

    char content_type[128];
    if (httpd_req_get_hdr_value_str(req, "Content-Type", content_type, sizeof(content_type)) != ESP_OK)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"NO_CONTENT_TYPE\"}");
        goto cleanup;
    }
    char *b = strstr(content_type, "boundary=");
    if (!b)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"NO_BOUNDARY\"}");
        goto cleanup;
    }
    b += strlen("boundary=");
    char boundary[70];
    strncpy(boundary, b, sizeof(boundary));
    boundary[sizeof(boundary) - 1] = '\0';
    char *semi = strchr(boundary, ';');
    if (semi)
    {
        *semi = '\0';
    }
    size_t blen = strlen(boundary);
    if (blen >= 2 && boundary[0] == '"' && boundary[blen - 1] == '"')
    {
        memmove(boundary, boundary + 1, blen - 2);
        boundary[blen - 2] = '\0';
    }
    if (boundary[0] == '\0')
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"NO_BOUNDARY\"}");
        goto cleanup;
    }

    char *header_buf = s_upload_header;
    int header_len = 0;
    bool header_done = false;
    char filename[MAX_NAME_LEN] = {0};
    char full_path[MAX_PATH_LEN] = {0};
    char tmp_path[MAX_PATH_LEN] = {0};

    char boundary_marker[80];
    size_t marker_len = 0;
    char *tail = s_upload_tail;
    size_t tail_len = 0;
    int64_t last_data_us = esp_timer_get_time();

    int remaining = req->content_len;
    int r = 0;
    while (!header_done && remaining > 0)
    {
        int to_read = remaining > (int)UPLOAD_RECV_BUF_SIZE ? (int)UPLOAD_RECV_BUF_SIZE : remaining;
        int64_t t0 = esp_timer_get_time();
        r = httpd_req_recv(req, (char *)recv_buf, to_read);
        int64_t t1 = esp_timer_get_time();
        if (r == HTTPD_SOCK_ERR_TIMEOUT)
        {
            if ((t1 - last_data_us) >= (int64_t)UPLOAD_IDLE_TIMEOUT_US)
            {
                send_json_error(req, "408 Request Timeout", "{\"error\":\"RECV_TIMEOUT\"}");
                goto cleanup;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (r <= 0)
        {
            send_json_error(req, "400 Bad Request", "{\"error\":\"RECV_FAIL\"}");
            goto cleanup;
        }
        remaining -= r;
        last_data_us = t1;
        upload_stats_add_recv(&ctx, (uint32_t)r, (uint64_t)(t1 - t0));
        upload_stats_log(&ctx, t1, false);

        if (header_len < (int)UPLOAD_HEADER_SIZE - 1)
        {
            int to_copy = r;
            int space = (int)UPLOAD_HEADER_SIZE - 1 - header_len;
            if (to_copy > space)
            {
                to_copy = space;
            }
            if (to_copy > 0)
            {
                memcpy(header_buf + header_len, recv_buf, to_copy);
                header_len += to_copy;
                header_buf[header_len] = '\0';
            }
        }
        size_t header_mark = 0;
        char *header_end = find_header_end(header_buf, (size_t)header_len, &header_mark);
        if (header_end)
        {
            header_done = true;
            if (!extract_filename(header_buf, filename, sizeof(filename)))
            {
                send_json_error(req, "400 Bad Request", "{\"error\":\"NO_FILENAME\"}");
                goto cleanup;
            }
            char clean_name[MAX_NAME_LEN];
            if (!sanitize_name(filename, clean_name, sizeof(clean_name)))
            {
                send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_NAME\"}");
                goto cleanup;
            }
            strncpy(filename, clean_name, sizeof(filename));
            filename[sizeof(filename) - 1] = '\0';

            char rel_file[MAX_PATH_LEN];
            if (!build_rel_child(rel_dir, filename, rel_file, sizeof(rel_file)))
            {
                send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_TOO_LONG\"}");
                goto cleanup;
            }
            if (use_queue)
            {
                esp_err_t prep = file_queue_prepare_upload(rel_file,
                                                           overwrite,
                                                           full_path,
                                                           sizeof(full_path),
                                                           tmp_path,
                                                           sizeof(tmp_path),
                                                           &target_exists);
                if (prep == ESP_ERR_INVALID_ARG || prep == ESP_ERR_INVALID_SIZE)
                {
                    send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
                }
                else if (prep == ESP_ERR_INVALID_STATE)
                {
                    send_json_error(req, "409 Conflict", "{\"error\":\"FILE_EXISTS\"}");
                }
                else if (prep != ESP_OK)
                {
                    send_json_error(req, "500 Internal Server Error", "{\"error\":\"QUEUE_NOT_READY\"}");
                }
                if (prep != ESP_OK)
                {
                    goto cleanup;
                }
            }
            else
            {
                if (!build_fs_path(rel_file, full_path, sizeof(full_path)))
                {
                    send_json_error(req, "500 Internal Server Error", "{\"error\":\"PATH_FAIL\"}");
                    goto cleanup;
                }
                struct stat st;
                if (stat(full_path, &st) == 0)
                {
                    if (S_ISDIR(st.st_mode))
                    {
                        send_json_error(req, "409 Conflict", "{\"error\":\"IS_DIRECTORY\"}");
                        goto cleanup;
                    }
                    if (!overwrite)
                    {
                        send_json_error(req, "409 Conflict", "{\"error\":\"FILE_EXISTS\"}");
                        goto cleanup;
                    }
                    target_exists = true;
                }

                if (!build_suffix_path(full_path, ".part", tmp_path, sizeof(tmp_path)))
                {
                    send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_TOO_LONG\"}");
                    goto cleanup;
                }
                unlink(tmp_path);
            }

            fp = fopen(tmp_path, "wb");
            if (!fp)
            {
                send_json_error(req, "500 Internal Server Error", "{\"error\":\"OPEN_FAIL\"}");
                goto cleanup;
            }
            setvbuf(fp, s_upload_file_buf, _IOFBF, sizeof(s_upload_file_buf));

            if (!upload_ctx_start(&ctx, fp, NULL))
            {
                send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM_CTX\"}");
                goto cleanup;
            }
            ctx_started = true;

            snprintf(boundary_marker, sizeof(boundary_marker), "\r\n--%s", boundary);
            marker_len = strlen(boundary_marker);
            if (marker_len + 1 > sizeof(s_upload_tail))
            {
                send_json_error(req, "400 Bad Request", "{\"error\":\"BOUNDARY_TOO_LONG\"}");
                goto cleanup;
            }

            char *data_start = header_end + (header_mark ? header_mark : 4);
            int data_len = header_len - (int)(data_start - header_buf);
            if (data_len > 0)
            {
                if (!upload_ringbuf_send(&ctx, (const uint8_t *)data_start, (size_t)data_len))
                {
                    send_json_error(req, "500 Internal Server Error", "{\"error\":\"WRITE_FAIL\"}");
                    goto cleanup;
                }
            }

            bool done = false;
            r = 0;
            while (!done)
            {
                if (r == 0 && remaining > 0)
                {
                    int to_read2 = remaining > (int)UPLOAD_RECV_BUF_SIZE ? (int)UPLOAD_RECV_BUF_SIZE : remaining;
                    int64_t rt0 = esp_timer_get_time();
                    r = httpd_req_recv(req, (char *)recv_buf, to_read2);
                    int64_t rt1 = esp_timer_get_time();
                    if (r == HTTPD_SOCK_ERR_TIMEOUT)
                    {
                        if ((rt1 - last_data_us) >= (int64_t)UPLOAD_IDLE_TIMEOUT_US)
                        {
                            send_json_error(req, "408 Request Timeout", "{\"error\":\"RECV_TIMEOUT\"}");
                            goto cleanup;
                        }
                        vTaskDelay(pdMS_TO_TICKS(10));
                        r = 0;
                        continue;
                    }
                    if (r <= 0)
                    {
                        send_json_error(req, "400 Bad Request", "{\"error\":\"RECV_FAIL\"}");
                        goto cleanup;
                    }
                    remaining -= r;
                    last_data_us = rt1;
                    upload_stats_add_recv(&ctx, (uint32_t)r, (uint64_t)(rt1 - rt0));
                    upload_stats_log(&ctx, rt1, false);
                }
                if (r == 0 && remaining == 0)
                {
                    break;
                }

                size_t work_len = 0;
                if (tail_len > 0)
                {
                    memcpy(work_buf, tail, tail_len);
                    work_len += tail_len;
                }
                if (r > 0)
                {
                    memcpy(work_buf + work_len, recv_buf, (size_t)r);
                    work_len += (size_t)r;
                }

                char *pos = NULL;
                if (work_len >= marker_len)
                {
                    pos = find_seq((const char *)work_buf, work_len, boundary_marker, marker_len);
                }
                if (pos)
                {
                    size_t data_bytes = (size_t)((uint8_t *)pos - work_buf);
                    if (data_bytes > 0)
                    {
                        if (!upload_ringbuf_send(&ctx, work_buf, data_bytes))
                        {
                            send_json_error(req, "500 Internal Server Error", "{\"error\":\"WRITE_FAIL\"}");
                            goto cleanup;
                        }
                    }
                    done = true;
                }
                else
                {
                    size_t keep = marker_len > 1 ? marker_len - 1 : 0;
                    if (work_len > keep)
                    {
                        size_t write_len = work_len - keep;
                        if (!upload_ringbuf_send(&ctx, work_buf, write_len))
                        {
                            send_json_error(req, "500 Internal Server Error", "{\"error\":\"WRITE_FAIL\"}");
                            goto cleanup;
                        }
                        if (keep > 0)
                        {
                            memcpy(tail, work_buf + write_len, keep);
                            tail_len = keep;
                        }
                        else
                        {
                            tail_len = 0;
                        }
                    }
                    else
                    {
                        memcpy(tail, work_buf, work_len);
                        tail_len = work_len;
                    }
                }
                r = 0;
            }

            while (remaining > 0)
            {
                int to_read3 = remaining > (int)UPLOAD_RECV_BUF_SIZE ? (int)UPLOAD_RECV_BUF_SIZE : remaining;
                int64_t rt0 = esp_timer_get_time();
                int d = httpd_req_recv(req, (char *)recv_buf, to_read3);
                int64_t rt1 = esp_timer_get_time();
                if (d == HTTPD_SOCK_ERR_TIMEOUT)
                {
                    if ((rt1 - last_data_us) >= (int64_t)UPLOAD_IDLE_TIMEOUT_US)
                    {
                        send_json_error(req, "408 Request Timeout", "{\"error\":\"RECV_TIMEOUT\"}");
                        goto cleanup;
                    }
                    vTaskDelay(pdMS_TO_TICKS(10));
                    continue;
                }
                if (d <= 0)
                {
                    break;
                }
                remaining -= d;
                last_data_us = rt1;
                upload_stats_add_recv(&ctx, (uint32_t)d, (uint64_t)(rt1 - rt0));
                upload_stats_log(&ctx, rt1, false);
            }

            result = upload_ctx_finish(&ctx);
            upload_stats_log(&ctx, esp_timer_get_time(), true);
            if (result != ESP_OK)
            {
                send_json_error(req, "500 Internal Server Error", "{\"error\":\"WRITE_FAIL\"}");
                goto cleanup;
            }

            if (replace_file_from_temp(tmp_path, full_path, target_exists) != ESP_OK)
            {
                send_json_error(req, "500 Internal Server Error", "{\"error\":\"RENAME_FAIL\"}");
                goto cleanup;
            }
            apply_mtime_if_needed(full_path, mtime_ms);
            if (!use_queue)
            {
                (void)file_queue_refresh_manifest_from_sd();
            }

            httpd_resp_set_type(req, "application/json");
            httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
            upload_ok = true;
            goto cleanup;
        }
        if (!header_done && header_len >= (int)UPLOAD_HEADER_SIZE - 1)
        {
            send_json_error(req, "400 Bad Request", "{\"error\":\"HEADER_TOO_LARGE\"}");
            goto cleanup;
        }
    }

    send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_MULTIPART\"}");

cleanup:
    if (ctx_started && !upload_ok)
    {
        upload_ctx_finish(&ctx);
    }
    else if (!ctx_started && fp)
    {
        fclose(fp);
    }
    if (!upload_ok && tmp_path[0])
    {
        unlink(tmp_path);
    }
    upload_free_buf(recv_buf, recv_fallback);
    upload_free_buf(work_buf, work_fallback);
    fileop_unlock();
    return result;
}

static esp_err_t http_fs_upload_raw(httpd_req_t *req)
{
    bool use_queue = msc_get_state() == MSC_STATE_USB_ATTACHED;
    if (!use_queue && !fs_gate(req))
    {
        drain_body(req);
        return ESP_OK;
    }
    if (!fileop_try_lock(req))
    {
        drain_body(req);
        return ESP_OK;
    }

    esp_err_t result = ESP_OK;
    upload_ctx_t ctx = {0};
    ctx.mux = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    ctx.start_us = esp_timer_get_time();
    ctx.last_log_us = ctx.start_us;
    FILE *fp = NULL;
    bool ctx_started = false;
    bool upload_ok = false;
    bool target_exists = false;

    bool recv_fallback = false;
    uint8_t *recv_buf = upload_alloc_buf(UPLOAD_RECV_BUF_SIZE, s_upload_recv_fallback, &recv_fallback);
    if (!recv_buf)
    {
        log_upload_heap("raw_recv_buf");
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM_BUFFERS\"}");
        goto cleanup;
    }

    char rel_dir[MAX_PATH_LEN];
    if (!get_query_path(req, rel_dir, sizeof(rel_dir)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        goto cleanup;
    }
    char name_raw[MAX_NAME_LEN];
    if (!get_query_value(req, "name", name_raw, sizeof(name_raw)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"NO_NAME\"}");
        goto cleanup;
    }
    char clean_name[MAX_NAME_LEN];
    if (!sanitize_name(name_raw, clean_name, sizeof(clean_name)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_NAME\"}");
        goto cleanup;
    }
    bool overwrite = get_query_flag(req, "overwrite");
    uint64_t mtime_ms = 0;
    get_query_u64(req, "mtime", &mtime_ms);

    char rel_file[MAX_PATH_LEN];
    if (!build_rel_child(rel_dir, clean_name, rel_file, sizeof(rel_file)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_TOO_LONG\"}");
        goto cleanup;
    }
    char full_path[MAX_PATH_LEN];
    char tmp_path[MAX_PATH_LEN] = {0};
    int64_t last_data_us = esp_timer_get_time();
    if (use_queue)
    {
        esp_err_t prep = file_queue_prepare_upload(rel_file,
                                                   overwrite,
                                                   full_path,
                                                   sizeof(full_path),
                                                   tmp_path,
                                                   sizeof(tmp_path),
                                                   &target_exists);
        if (prep == ESP_ERR_INVALID_ARG || prep == ESP_ERR_INVALID_SIZE)
        {
            send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        }
        else if (prep == ESP_ERR_INVALID_STATE)
        {
            send_json_error(req, "409 Conflict", "{\"error\":\"FILE_EXISTS\"}");
        }
        else if (prep != ESP_OK)
        {
            send_json_error(req, "500 Internal Server Error", "{\"error\":\"QUEUE_NOT_READY\"}");
        }
        if (prep != ESP_OK)
        {
            goto cleanup;
        }
    }
    else
    {
        if (!build_fs_path(rel_file, full_path, sizeof(full_path)))
        {
            send_json_error(req, "500 Internal Server Error", "{\"error\":\"PATH_FAIL\"}");
            goto cleanup;
        }
        struct stat st;
        if (stat(full_path, &st) == 0)
        {
            if (S_ISDIR(st.st_mode))
            {
                send_json_error(req, "409 Conflict", "{\"error\":\"IS_DIRECTORY\"}");
                goto cleanup;
            }
            if (!overwrite)
            {
                send_json_error(req, "409 Conflict", "{\"error\":\"FILE_EXISTS\"}");
                goto cleanup;
            }
            target_exists = true;
        }

        if (!build_suffix_path(full_path, ".part", tmp_path, sizeof(tmp_path)))
        {
            send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_TOO_LONG\"}");
            goto cleanup;
        }
        unlink(tmp_path);
    }

    int remaining = req->content_len;
    if (remaining <= 0)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"NO_BODY\"}");
        goto cleanup;
    }

    fp = fopen(tmp_path, "wb");
    if (!fp)
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"OPEN_FAIL\"}");
        goto cleanup;
    }
    setvbuf(fp, s_upload_file_buf, _IOFBF, sizeof(s_upload_file_buf));
    if (!upload_ctx_start(&ctx, fp, NULL))
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM_CTX\"}");
        goto cleanup;
    }
    ctx_started = true;

    while (remaining > 0)
    {
        int to_read = remaining > (int)UPLOAD_RECV_BUF_SIZE ? (int)UPLOAD_RECV_BUF_SIZE : remaining;
        int64_t t0 = esp_timer_get_time();
        int r = httpd_req_recv(req, (char *)recv_buf, to_read);
        int64_t t1 = esp_timer_get_time();
        if (r == HTTPD_SOCK_ERR_TIMEOUT)
        {
            if ((t1 - last_data_us) >= (int64_t)UPLOAD_IDLE_TIMEOUT_US)
            {
                send_json_error(req, "408 Request Timeout", "{\"error\":\"RECV_TIMEOUT\"}");
                goto cleanup;
            }
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        if (r <= 0)
        {
            send_json_error(req, "400 Bad Request", "{\"error\":\"RECV_FAIL\"}");
            goto cleanup;
        }
        remaining -= r;
        last_data_us = t1;
        upload_stats_add_recv(&ctx, (uint32_t)r, (uint64_t)(t1 - t0));
        upload_stats_log(&ctx, t1, false);
        if (!upload_ringbuf_send(&ctx, recv_buf, (size_t)r))
        {
            send_json_error(req, "500 Internal Server Error", "{\"error\":\"WRITE_FAIL\"}");
            goto cleanup;
        }
    }

    result = upload_ctx_finish(&ctx);
    upload_stats_log(&ctx, esp_timer_get_time(), true);
    if (result != ESP_OK)
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"WRITE_FAIL\"}");
        goto cleanup;
    }
    if (replace_file_from_temp(tmp_path, full_path, target_exists) != ESP_OK)
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"RENAME_FAIL\"}");
        goto cleanup;
    }
    apply_mtime_if_needed(full_path, mtime_ms);
    if (!use_queue)
    {
        (void)file_queue_refresh_manifest_from_sd();
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    upload_ok = true;

cleanup:
    if (ctx_started && !upload_ok)
    {
        upload_ctx_finish(&ctx);
    }
    else if (!ctx_started && fp)
    {
        fclose(fp);
    }
    if (!upload_ok && tmp_path[0])
    {
        unlink(tmp_path);
    }
    upload_free_buf(recv_buf, recv_fallback);
    fileop_unlock();
    return result;
}

static esp_err_t send_download_file(httpd_req_t *req, const char *log_path, const char *full_path)
{
    struct stat st;
    if (stat(full_path, &st) != 0)
    {
        send_json_error(req, "404 Not Found", "{\"error\":\"NOT_FOUND\"}");
        return ESP_OK;
    }
    if (S_ISDIR(st.st_mode))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"IS_DIRECTORY\"}");
        return ESP_OK;
    }

    ESP_LOGI(TAG, "download start: %s size=%lld", log_path ? log_path : full_path, (long long)st.st_size);

    char *size_hdr = heap_caps_malloc(32, MALLOC_CAP_8BIT);
    if (!size_hdr)
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM\"}");
        return ESP_OK;
    }
    snprintf(size_hdr, 32, "%lld", (long long)st.st_size);

    httpd_resp_set_hdr(req, "X-Content-Length", size_hdr);
    httpd_resp_set_type(req, "application/octet-stream");

    FILE *fp = fopen(full_path, "rb");
    if (!fp)
    {
        heap_caps_free(size_hdr);
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"OPEN_FAIL\"}");
        return ESP_OK;
    }

    size_t buf_size = 0;
    char *buf = download_alloc_buf(&buf_size);
    if (!buf)
    {
        fclose(fp);
        heap_caps_free(size_hdr);
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"NO_MEM\"}");
        return ESP_OK;
    }
    ESP_LOGI(TAG, "download buffer=%u", (unsigned)buf_size);

#if WEBFS_METRICS
    int64_t start_us = esp_timer_get_time();
    int64_t last_log = start_us;
    uint64_t bytes_sent = 0;
    uint32_t send_fail = 0;
#endif

    size_t n = 0;
    while ((n = fread(buf, 1, buf_size, fp)) > 0)
    {
        esp_err_t send_err = httpd_resp_send_chunk(req, buf, n);
        if (send_err != ESP_OK)
        {
            ESP_LOGW(TAG, "download send failed: %s", esp_err_to_name(send_err));
#if WEBFS_DOWNLOAD_METRICS
            send_fail++;
#endif
            fclose(fp);
            heap_caps_free(buf);
            heap_caps_free(size_hdr);
            return ESP_OK;
        }
#if WEBFS_METRICS
        bytes_sent += n;
        int64_t now_us = esp_timer_get_time();
        if (now_us - last_log >= 1000000)
        {
            double elapsed_s = (double)(now_us - start_us) / 1e6;
            double avg_kbps = elapsed_s > 0.0 ? (double)bytes_sent / 1024.0 / elapsed_s : 0.0;
            ESP_LOGI(TAG, "download stats: bytes=%llu avg=%.1f KB/s fail=%u",
                     (unsigned long long)bytes_sent, avg_kbps, (unsigned)send_fail);
            last_log = now_us;
        }
#endif
    }

    fclose(fp);
    heap_caps_free(buf);
    heap_caps_free(size_hdr);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t http_fs_download(httpd_req_t *req)
{
    if (!fs_gate(req))
    {
        return ESP_OK;
    }
    if (!fileop_try_lock(req))
    {
        return ESP_OK;
    }

    char rel_path[MAX_PATH_LEN];
    if (!get_query_path(req, rel_path, sizeof(rel_path)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        goto cleanup;
    }
    if (strcmp(rel_path, "/") == 0)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        goto cleanup;
    }

    char full_path[MAX_PATH_LEN];
    if (!build_fs_path(rel_path, full_path, sizeof(full_path)))
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"PATH_FAIL\"}");
        goto cleanup;
    }

    (void)send_download_file(req, rel_path, full_path);
    fileop_unlock();
    return ESP_OK;

cleanup:
    fileop_unlock();
    return ESP_OK;
}

static esp_err_t http_fs_mkdir(httpd_req_t *req)
{
    if (!fs_gate(req))
    {
        return ESP_OK;
    }
    if (!fileop_try_lock(req))
    {
        drain_body(req);
        return ESP_OK;
    }

    char body[MAX_BODY_LEN];
    if (!read_body(req, body, sizeof(body)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_BODY\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char path_raw[MAX_PATH_LEN] = "/";
    char name_raw[MAX_NAME_LEN] = {0};
    json_get_string(body, "path", path_raw, sizeof(path_raw));
    if (!json_get_string(body, "name", name_raw, sizeof(name_raw)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"NAME_REQUIRED\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char rel_dir[MAX_PATH_LEN];
    if (!normalize_path(path_raw, rel_dir, sizeof(rel_dir)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char name[MAX_NAME_LEN];
    if (!sanitize_name(name_raw, name, sizeof(name)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_NAME\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char rel_path[MAX_PATH_LEN];
    if (!build_rel_child(rel_dir, name, rel_path, sizeof(rel_path)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_TOO_LONG\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char full_path[MAX_PATH_LEN];
    if (!build_fs_path(rel_path, full_path, sizeof(full_path)))
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"PATH_FAIL\"}");
        fileop_unlock();
        return ESP_OK;
    }

    if (mkdir(full_path, 0775) != 0)
    {
        if (errno == EEXIST)
        {
            send_json_error(req, "409 Conflict", "{\"error\":\"FILE_EXISTS\"}");
        }
        else
        {
            send_json_error(req, "500 Internal Server Error", "{\"error\":\"MKDIR_FAIL\"}");
        }
        fileop_unlock();
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    (void)file_queue_refresh_manifest_from_sd();
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    fileop_unlock();
    return ESP_OK;
}

static esp_err_t http_queue_download_stage(httpd_req_t *req)
{
    if (!fileop_try_lock(req))
    {
        drain_body(req);
        return ESP_OK;
    }

    char body[MAX_BODY_LEN];
    char rel_path[FILE_QUEUE_PATH_LEN] = {0};
    if (!read_body(req, body, sizeof(body)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_BODY\"}");
        fileop_unlock();
        return ESP_OK;
    }
    if (!json_get_string(body, "path", rel_path, sizeof(rel_path)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_REQUIRED\"}");
        fileop_unlock();
        return ESP_OK;
    }

    esp_err_t err = file_queue_stage_download(rel_path);
    if (err == ESP_ERR_INVALID_ARG || err == ESP_ERR_INVALID_SIZE)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        fileop_unlock();
        return ESP_OK;
    }
    if (err != ESP_OK)
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"QUEUE_STAGE_FAIL\"}");
        fileop_unlock();
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"ok\":true,\"queued\":true}", HTTPD_RESP_USE_STRLEN);
    fileop_unlock();
    return ESP_OK;
}

static esp_err_t http_queue_download(httpd_req_t *req)
{
    if (!fileop_try_lock(req))
    {
        return ESP_OK;
    }

    char rel_path[MAX_PATH_LEN];
    char export_path[FILE_QUEUE_PATH_LEN];
    if (!get_query_path(req, rel_path, sizeof(rel_path)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        goto cleanup;
    }
    if (strcmp(rel_path, "/") == 0)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        goto cleanup;
    }
    esp_err_t err = file_queue_prepare_export_download(rel_path[0] == '/' ? rel_path + 1 : rel_path,
                                                       export_path,
                                                       sizeof(export_path),
                                                       NULL,
                                                       NULL);
    if (err == ESP_ERR_INVALID_ARG || err == ESP_ERR_INVALID_SIZE)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        goto cleanup;
    }
    if (err == ESP_ERR_NOT_FOUND)
    {
        send_json_error(req, "404 Not Found", "{\"error\":\"NOT_FOUND\"}");
        goto cleanup;
    }
    if (err != ESP_OK)
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"OPEN_FAIL\"}");
        goto cleanup;
    }

    (void)send_download_file(req, rel_path, export_path);
    fileop_unlock();
    return ESP_OK;

cleanup:
    fileop_unlock();
    return ESP_OK;
}

static esp_err_t http_fs_delete(httpd_req_t *req)
{
    if (!fileop_try_lock(req))
    {
        drain_body(req);
        return ESP_OK;
    }

    char body[MAX_BODY_LEN];
    if (!read_body(req, body, sizeof(body)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_BODY\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char path_raw[MAX_PATH_LEN] = {0};
    if (!json_get_string(body, "path", path_raw, sizeof(path_raw)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_REQUIRED\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char rel_path[MAX_PATH_LEN];
    if (!normalize_path(path_raw, rel_path, sizeof(rel_path)) || strcmp(rel_path, "/") == 0)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        fileop_unlock();
        return ESP_OK;
    }

    if (msc_get_state() == MSC_STATE_USB_ATTACHED)
    {
        esp_err_t stage_err = file_queue_stage_delete(rel_path[0] == '/' ? rel_path + 1 : rel_path);
        if (stage_err == ESP_ERR_INVALID_ARG || stage_err == ESP_ERR_INVALID_SIZE)
        {
            send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        }
        else if (stage_err != ESP_OK)
        {
            send_json_error(req, "500 Internal Server Error", "{\"error\":\"DELETE_QUEUE_FAIL\"}");
        }
        else
        {
            httpd_resp_set_type(req, "application/json");
            httpd_resp_send(req, "{\"ok\":true,\"queued\":true}", HTTPD_RESP_USE_STRLEN);
        }
        fileop_unlock();
        return ESP_OK;
    }

    if (!fs_gate(req))
    {
        fileop_unlock();
        return ESP_OK;
    }

    char full_path[MAX_PATH_LEN];
    if (!build_fs_path(rel_path, full_path, sizeof(full_path)))
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"PATH_FAIL\"}");
        fileop_unlock();
        return ESP_OK;
    }

    struct stat st;
    if (stat(full_path, &st) != 0)
    {
        send_json_error(req, "404 Not Found", "{\"error\":\"NOT_FOUND\"}");
        fileop_unlock();
        return ESP_OK;
    }
    if (S_ISDIR(st.st_mode))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"IS_DIRECTORY\"}");
        fileop_unlock();
        return ESP_OK;
    }

    if (unlink(full_path) != 0)
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"DELETE_FAIL\"}");
        fileop_unlock();
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    (void)file_queue_refresh_manifest_from_sd();
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    fileop_unlock();
    return ESP_OK;
}

static esp_err_t http_fs_rename(httpd_req_t *req)
{
    if (!fs_gate(req))
    {
        return ESP_OK;
    }
    if (!fileop_try_lock(req))
    {
        drain_body(req);
        return ESP_OK;
    }

    char body[MAX_BODY_LEN];
    if (!read_body(req, body, sizeof(body)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_BODY\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char path_raw[MAX_PATH_LEN] = {0};
    char new_raw[MAX_NAME_LEN] = {0};
    if (!json_get_string(body, "path", path_raw, sizeof(path_raw)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_REQUIRED\"}");
        fileop_unlock();
        return ESP_OK;
    }
    if (!json_get_string(body, "new_name", new_raw, sizeof(new_raw)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"NEW_NAME_REQUIRED\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char rel_old[MAX_PATH_LEN];
    if (!normalize_path(path_raw, rel_old, sizeof(rel_old)) || strcmp(rel_old, "/") == 0)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char new_name[MAX_NAME_LEN];
    if (!sanitize_name(new_raw, new_name, sizeof(new_name)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_NAME\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char dir_path[MAX_PATH_LEN];
    strncpy(dir_path, rel_old, sizeof(dir_path));
    dir_path[sizeof(dir_path) - 1] = '\0';
    char *slash = strrchr(dir_path, '/');
    if (!slash || slash == dir_path)
    {
        strncpy(dir_path, "/", sizeof(dir_path));
    }
    else
    {
        *slash = '\0';
    }

    char rel_new[MAX_PATH_LEN];
    if (!build_rel_child(dir_path, new_name, rel_new, sizeof(rel_new)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_TOO_LONG\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char full_old[MAX_PATH_LEN];
    char full_new[MAX_PATH_LEN];
    if (!build_fs_path(rel_old, full_old, sizeof(full_old)) ||
        !build_fs_path(rel_new, full_new, sizeof(full_new)))
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"PATH_FAIL\"}");
        fileop_unlock();
        return ESP_OK;
    }

    struct stat st;
    if (stat(full_old, &st) != 0)
    {
        send_json_error(req, "404 Not Found", "{\"error\":\"NOT_FOUND\"}");
        fileop_unlock();
        return ESP_OK;
    }
    if (stat(full_new, &st) == 0)
    {
        send_json_error(req, "409 Conflict", "{\"error\":\"FILE_EXISTS\"}");
        fileop_unlock();
        return ESP_OK;
    }

    if (rename(full_old, full_new) != 0)
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"RENAME_FAIL\"}");
        fileop_unlock();
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    fileop_unlock();
    return ESP_OK;
}

static esp_err_t http_usb_detach(httpd_req_t *req)
{
    if (web_fs_is_busy())
    {
        send_json_error(req, "423 Locked", "{\"error\":\"FILEOP_IN_PROGRESS\"}");
        return ESP_OK;
    }
    if (!fileop_try_lock(req))
    {
        return ESP_OK;
    }
    esp_err_t err = msc_detach();
    httpd_resp_set_type(req, "application/json");
    if (err == ESP_OK)
    {
        uint32_t synced = 0;
        uint32_t failed = 0;
        esp_err_t sync_err = file_queue_sync_to_sd(&synced, &failed);
        char resp[128];
        snprintf(resp,
                 sizeof(resp),
                 "{\"ok\":%s,\"mode\":\"DETACHED\",\"synced\":%u,\"failed\":%u}",
                 (sync_err == ESP_OK) ? "true" : "false",
                 (unsigned)synced,
                 (unsigned)failed);
        httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
        fileop_unlock();
        return ESP_OK;
    }
    httpd_resp_send(req, "{\"ok\":false,\"error\":\"DETACH_FAIL\"}", HTTPD_RESP_USE_STRLEN);
    fileop_unlock();
    return ESP_OK;
}

static esp_err_t http_usb_attach(httpd_req_t *req)
{
    if (web_fs_is_busy())
    {
        send_json_error(req, "423 Locked", "{\"error\":\"FILEOP_IN_PROGRESS\"}");
        return ESP_OK;
    }
    esp_err_t err = msc_attach();
    httpd_resp_set_type(req, "application/json");
    if (err == ESP_OK)
    {
        httpd_resp_send(req, "{\"ok\":true,\"mode\":\"ATTACHED\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    httpd_resp_send(req, "{\"ok\":false,\"error\":\"ATTACH_FAIL\"}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t http_queue_delete(httpd_req_t *req)
{
    if (!fileop_try_lock(req))
    {
        drain_body(req);
        return ESP_OK;
    }

    char body[MAX_BODY_LEN];
    if (!read_body(req, body, sizeof(body)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_BODY\"}");
        fileop_unlock();
        return ESP_OK;
    }

    char rel_path[FILE_QUEUE_PATH_LEN] = {0};
    char state[FILE_QUEUE_STATE_LEN] = {0};
    if (!json_get_string(body, "path", rel_path, sizeof(rel_path)))
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"PATH_REQUIRED\"}");
        fileop_unlock();
        return ESP_OK;
    }
    (void)json_get_string(body, "state", state, sizeof(state));

    esp_err_t err = file_queue_delete(rel_path, state[0] ? state : NULL);
    if (err == ESP_ERR_INVALID_ARG || err == ESP_ERR_INVALID_SIZE)
    {
        send_json_error(req, "400 Bad Request", "{\"error\":\"BAD_PATH\"}");
        fileop_unlock();
        return ESP_OK;
    }
    if (err == ESP_ERR_NOT_FOUND)
    {
        send_json_error(req, "404 Not Found", "{\"error\":\"NOT_FOUND\"}");
        fileop_unlock();
        return ESP_OK;
    }
    if (err != ESP_OK)
    {
        send_json_error(req, "500 Internal Server Error", "{\"error\":\"DELETE_FAIL\"}");
        fileop_unlock();
        return ESP_OK;
    }

    httpd_resp_set_type(req, "application/json");
    (void)file_queue_refresh_manifest_from_sd();
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    fileop_unlock();
    return ESP_OK;
}

static esp_err_t http_queue_status_get(httpd_req_t *req)
{
    file_queue_status_t status = {0};
    file_queue_get_status(&status);

    cJSON *root = cJSON_CreateObject();
    if (!root)
    {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }

    cJSON_AddBoolToObject(root, "initialized", status.initialized);
    cJSON_AddBoolToObject(root, "backend_ready", status.backend_ready);
    cJSON_AddBoolToObject(root, "sync_in_progress", status.sync_in_progress);
    cJSON_AddBoolToObject(root, "has_pending", status.has_pending);
    cJSON_AddNumberToObject(root, "pending_count", status.pending_count);
    cJSON_AddNumberToObject(root, "failed_count", status.failed_count);
    cJSON_AddNumberToObject(root, "pending_bytes", (double)status.pending_bytes);

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json)
    {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return ESP_OK;
}

static esp_err_t http_queue_list_get(httpd_req_t *req)
{
    size_t count = file_queue_get_items(s_queue_items_buf, FILE_QUEUE_ITEMS_MAX);

    cJSON *root = cJSON_CreateObject();
    cJSON *items = cJSON_CreateArray();
    if (!root || !items)
    {
        cJSON_Delete(root);
        cJSON_Delete(items);
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }

    cJSON_AddNumberToObject(root, "count", count);
    cJSON_AddItemToObject(root, "items", items);

    for (size_t i = 0; i < count; ++i)
    {
        const file_queue_item_t *entry = &s_queue_items_buf[i];
        cJSON *item = cJSON_CreateObject();
        if (!item)
        {
            cJSON_Delete(root);
            httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
            return ESP_FAIL;
        }
        cJSON_AddStringToObject(item, "name", entry->name);
        cJSON_AddStringToObject(item, "state", entry->state);
        cJSON_AddNumberToObject(item, "size_bytes", entry->size_bytes);
        cJSON_AddNumberToObject(item, "mtime", (double)entry->mtime);
        cJSON_AddItemToArray(items, item);
    }

    char *json = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json)
    {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    free(json);
    return ESP_OK;
}

esp_err_t web_fs_register_handlers(httpd_handle_t server)
{
    if (!server)
    {
        return ESP_ERR_INVALID_ARG;
    }

    httpd_uri_t list = {
        .uri = "/api/fs/list",
        .method = HTTP_GET,
        .handler = http_fs_list,
        .user_ctx = NULL,
    };
    httpd_uri_t upload = {
        .uri = "/api/fs/upload",
        .method = HTTP_POST,
        .handler = http_fs_upload,
        .user_ctx = NULL,
    };
    httpd_uri_t upload_raw = {
        .uri = "/api/fs/upload_raw",
        .method = HTTP_POST,
        .handler = http_fs_upload_raw,
        .user_ctx = NULL,
    };
    httpd_uri_t download = {
        .uri = "/api/fs/download",
        .method = HTTP_GET,
        .handler = http_fs_download,
        .user_ctx = NULL,
    };
    httpd_uri_t mkdir_req = {
        .uri = "/api/fs/mkdir",
        .method = HTTP_POST,
        .handler = http_fs_mkdir,
        .user_ctx = NULL,
    };
    httpd_uri_t del_req = {
        .uri = "/api/fs/delete",
        .method = HTTP_POST,
        .handler = http_fs_delete,
        .user_ctx = NULL,
    };
    httpd_uri_t rename_req = {
        .uri = "/api/fs/rename",
        .method = HTTP_POST,
        .handler = http_fs_rename,
        .user_ctx = NULL,
    };
    httpd_uri_t queue_status = {
        .uri = "/api/queue/status",
        .method = HTTP_GET,
        .handler = http_queue_status_get,
        .user_ctx = NULL,
    };
    httpd_uri_t queue_list = {
        .uri = "/api/queue/list",
        .method = HTTP_GET,
        .handler = http_queue_list_get,
        .user_ctx = NULL,
    };
    httpd_uri_t queue_delete = {
        .uri = "/api/queue/delete",
        .method = HTTP_POST,
        .handler = http_queue_delete,
        .user_ctx = NULL,
    };
    httpd_uri_t queue_download_stage = {
        .uri = "/api/queue/download",
        .method = HTTP_POST,
        .handler = http_queue_download_stage,
        .user_ctx = NULL,
    };
    httpd_uri_t queue_download = {
        .uri = "/api/queue/download",
        .method = HTTP_GET,
        .handler = http_queue_download,
        .user_ctx = NULL,
    };
    httpd_uri_t usb_detach = {
        .uri = "/api/usb/detach",
        .method = HTTP_POST,
        .handler = http_usb_detach,
        .user_ctx = NULL,
    };
    httpd_uri_t usb_attach = {
        .uri = "/api/usb/attach",
        .method = HTTP_POST,
        .handler = http_usb_attach,
        .user_ctx = NULL,
    };
    httpd_uri_t usb_trace = {
        .uri = "/api/usb/trace",
        .method = HTTP_GET,
        .handler = http_usb_trace_get,
        .user_ctx = NULL,
    };
    httpd_uri_t usb_trace_clear = {
        .uri = "/api/usb/trace/clear",
        .method = HTTP_POST,
        .handler = http_usb_trace_clear,
        .user_ctx = NULL,
    };
    httpd_uri_t usb_trace_save = {
        .uri = "/api/usb/trace/save",
        .method = HTTP_POST,
        .handler = http_usb_trace_save,
        .user_ctx = NULL,
    };
    httpd_uri_t usb_trace_config = {
        .uri = "/api/usb/trace/config",
        .method = HTTP_POST,
        .handler = http_usb_trace_config,
        .user_ctx = NULL,
    };

    esp_err_t err = ESP_OK;
    if ((err = register_uri_checked(server, &list)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &upload)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &upload_raw)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &download)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &mkdir_req)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &del_req)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &rename_req)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &queue_status)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &queue_list)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &queue_delete)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &queue_download_stage)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &queue_download)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &usb_detach)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &usb_attach)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &usb_trace)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &usb_trace_clear)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &usb_trace_save)) != ESP_OK) return err;
    if ((err = register_uri_checked(server, &usb_trace_config)) != ESP_OK) return err;
    return err;
}
