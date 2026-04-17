#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define USB_TRACE_RECENT_MAX 24

typedef enum {
    USB_TRACE_MODE_OFF = 0,
    USB_TRACE_MODE_FULL,
    USB_TRACE_MODE_COMPACT,
} usb_trace_mode_t;

typedef enum {
    USB_TRACE_EVENT_NONE = 0,
    USB_TRACE_EVENT_MSC_ATTACH,
    USB_TRACE_EVENT_MSC_DETACH,
    USB_TRACE_EVENT_HOST_SEEN,
    USB_TRACE_EVENT_HOST_LOST,
    USB_TRACE_EVENT_READ10,
    USB_TRACE_EVENT_WRITE10,
    USB_TRACE_EVENT_FLUSH,
    USB_TRACE_EVENT_START_STOP,
    USB_TRACE_EVENT_TEST_UNIT_READY,
    USB_TRACE_EVENT_INQUIRY,
    USB_TRACE_EVENT_READ_CAPACITY,
    USB_TRACE_EVENT_MODE_SENSE,
    USB_TRACE_EVENT_PREVENT_ALLOW_MEDIUM_REMOVAL,
    USB_TRACE_EVENT_SYNCHRONIZE_CACHE,
    USB_TRACE_EVENT_OTHER_SCSI,
} usb_trace_event_type_t;

typedef enum {
    USB_TRACE_RESULT_NONE = 0,
    USB_TRACE_RESULT_OK = 1,
    USB_TRACE_RESULT_ERROR = 2,
} usb_trace_result_t;

enum {
    USB_TRACE_ENTRY_FLAG_COMPACT = 1u << 0,
};

typedef struct {
    uint32_t seq;
    uint32_t t_ms;
    uint32_t duration_ms;
    uint32_t lba_first;
    uint32_t lba_last;
    uint32_t lba_min;
    uint32_t lba_max;
    uint32_t blocks;
    uint32_t bytes;
    uint32_t sample_count;
    uint16_t offset;
    uint16_t max_blocks;
    uint8_t type;
    uint8_t opcode;
    uint8_t result;
    uint8_t flags;
    int32_t error_code;
} usb_trace_entry_t;

typedef struct {
    bool initialized;
    bool logging_enabled;
    bool session_active;
    bool usb_attached;
    bool host_connected;
    bool host_idle;
    bool media_active;
    bool can_save_snapshot;
    bool can_clear;
    bool last_save_ok;
    uint32_t buffer_bytes;
    uint32_t entry_capacity;
    uint32_t entries_stored;
    uint32_t total_events;
    uint32_t lost_events;
    uint32_t session_duration_ms;
    uint32_t first_activity_ms;
    uint32_t last_activity_ms;
    uint32_t last_read_ms;
    uint32_t last_write_ms;
    uint32_t last_flush_ms;
    uint32_t last_scsi_ms;
    uint32_t max_idle_gap_ms;
    uint32_t max_burst_events;
    uint32_t read10_count;
    uint32_t write10_count;
    uint32_t flush_count;
    uint32_t other_scsi_count;
    uint32_t error_count;
    uint64_t bytes_read;
    uint64_t bytes_written;
    uint32_t last_saved_log_index;
    uint32_t compact_interval_ms;
    usb_trace_mode_t mode;
    char last_saved_path[96];
    size_t recent_count;
    usb_trace_entry_t recent[USB_TRACE_RECENT_MAX];
} usb_trace_snapshot_t;

esp_err_t usb_trace_init(void);
void usb_trace_session_begin(void);
void usb_trace_session_end(void);
void usb_trace_clear(void);

esp_err_t usb_trace_configure(usb_trace_mode_t mode, uint32_t compact_interval_ms);
void usb_trace_get_config(usb_trace_mode_t *out_mode, uint32_t *out_compact_interval_ms);

void usb_trace_record_read10(uint32_t lba, uint32_t offset, uint32_t bytes, uint32_t block_size, esp_err_t result);
void usb_trace_record_write10(uint32_t lba, uint32_t offset, uint32_t bytes, uint32_t block_size, esp_err_t result);
void usb_trace_record_flush(esp_err_t result);
void usb_trace_record_test_unit_ready(esp_err_t result);
void usb_trace_record_inquiry(esp_err_t result);
void usb_trace_record_read_capacity(esp_err_t result);
void usb_trace_record_mode_sense(uint8_t opcode, uint32_t bytes, esp_err_t result);
void usb_trace_record_prevent_allow_medium_removal(esp_err_t result);
void usb_trace_record_synchronize_cache(esp_err_t result);
void usb_trace_record_start_stop(uint8_t opcode, uint32_t bytes, esp_err_t result);
void usb_trace_record_other_scsi(uint8_t opcode, uint32_t bytes, esp_err_t result);

void usb_trace_snapshot(usb_trace_snapshot_t *out_snapshot);
esp_err_t usb_trace_save_to_sd(char *out_path, size_t out_path_len, uint32_t *out_log_index);

const char *usb_trace_mode_name(usb_trace_mode_t mode);
const char *usb_trace_event_name(usb_trace_event_type_t type);
const char *usb_trace_opcode_name(uint8_t opcode);
const char *usb_trace_result_name(usb_trace_result_t result);

#ifdef __cplusplus
}
#endif
