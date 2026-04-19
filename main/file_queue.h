#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#define FILE_QUEUE_PATH_LEN 256
#define FILE_QUEUE_NAME_LEN FILE_QUEUE_PATH_LEN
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

typedef struct {
    char name[FILE_QUEUE_NAME_LEN];
    bool is_dir;
    uint32_t size_bytes;
    uint64_t mtime;
    bool recent;
} file_queue_fs_item_t;

esp_err_t file_queue_init(void);
void file_queue_deinit(void);
void file_queue_get_status(file_queue_status_t *out_status);
size_t file_queue_get_items(file_queue_item_t *out_items, size_t max_items);
bool file_queue_has_pending(void);
esp_err_t file_queue_prepare_boot_manifest(void);
esp_err_t file_queue_refresh_manifest_from_sd(void);
size_t file_queue_list_manifest_dir(const char *rel_path,
                                    file_queue_fs_item_t *out_items,
                                    size_t max_items,
                                    bool *out_complete);
bool file_queue_is_recent_sync_path(const char *rel_path);
esp_err_t file_queue_prepare_upload(const char *rel_path,
                                    bool overwrite,
                                    char *out_full_path,
                                    size_t out_full_len,
                                    char *out_tmp_path,
                                    size_t out_tmp_len,
                                    bool *out_target_exists);
esp_err_t file_queue_stage_delete(const char *rel_path);
esp_err_t file_queue_stage_download(const char *rel_path);
esp_err_t file_queue_prepare_export_download(const char *rel_path,
                                            char *out_full_path,
                                            size_t out_full_len,
                                            uint64_t *out_size,
                                            uint64_t *out_mtime);
esp_err_t file_queue_delete(const char *rel_path, const char *state);
esp_err_t file_queue_sync_to_sd(uint32_t *out_copied, uint32_t *out_failed);
