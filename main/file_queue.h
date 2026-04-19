#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#define FILE_QUEUE_NAME_LEN 96
#define FILE_QUEUE_STATE_LEN 16
#define FILE_QUEUE_ITEMS_MAX 32

typedef struct {
    bool initialized;
    bool backend_ready;
    bool sync_in_progress;
    bool has_pending;
    uint32_t pending_count;
    uint32_t failed_count;
    uint64_t pending_bytes;
} file_queue_status_t;

typedef struct {
    char name[FILE_QUEUE_NAME_LEN];
    char state[FILE_QUEUE_STATE_LEN];
    uint32_t size_bytes;
    uint64_t mtime;
} file_queue_item_t;

esp_err_t file_queue_init(void);
void file_queue_deinit(void);
void file_queue_get_status(file_queue_status_t *out_status);
size_t file_queue_get_items(file_queue_item_t *out_items, size_t max_items);
bool file_queue_has_pending(void);
