#include "file_queue.h"

#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <utime.h>

#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "wear_levelling.h"

#include "sdcard.h"

#define TAG "FILEQ"
#define FILE_QUEUE_MOUNT_POINT "/queuefs"
#define FILE_QUEUE_PART_LABEL "storage"
#define FILE_QUEUE_ROOT_DIR FILE_QUEUE_MOUNT_POINT "/inbox"

typedef struct {
    SemaphoreHandle_t mutex;
    wl_handle_t wl_handle;
    bool mounted;
    file_queue_status_t status;
} file_queue_ctx_t;

static file_queue_ctx_t s_queue = {
    .mutex = NULL,
    .wl_handle = WL_INVALID_HANDLE,
    .mounted = false,
    .status = {
        .initialized = false,
        .backend_ready = false,
        .sync_in_progress = false,
        .has_pending = false,
        .pending_count = 0,
        .failed_count = 0,
        .pending_bytes = 0,
    },
};

static esp_err_t ensure_mutex(void)
{
    if (s_queue.mutex) {
        return ESP_OK;
    }
    s_queue.mutex = xSemaphoreCreateMutex();
    return s_queue.mutex ? ESP_OK : ESP_ERR_NO_MEM;
}

static void queue_lock(void)
{
    if (s_queue.mutex) {
        xSemaphoreTake(s_queue.mutex, portMAX_DELAY);
    }
}

static void queue_unlock(void)
{
    if (s_queue.mutex) {
        xSemaphoreGive(s_queue.mutex);
    }
}

static bool ends_with(const char *value, const char *suffix)
{
    size_t value_len = value ? strlen(value) : 0;
    size_t suffix_len = suffix ? strlen(suffix) : 0;
    if (suffix_len == 0 || value_len < suffix_len) {
        return false;
    }
    return strcmp(value + value_len - suffix_len, suffix) == 0;
}

static bool should_skip_name(const char *name)
{
    return !name ||
           strcmp(name, ".") == 0 ||
           strcmp(name, "..") == 0 ||
           ends_with(name, ".part") ||
           ends_with(name, ".bak");
}

static bool copy_string(char *dst, size_t dst_len, const char *src)
{
    size_t len = src ? strlen(src) : 0;
    if (!dst || dst_len == 0 || len + 1 > dst_len) {
        return false;
    }
    if (len > 0) {
        memcpy(dst, src, len);
    }
    dst[len] = '\0';
    return true;
}

static bool join_path(char *out, size_t out_len, const char *left, const char *right)
{
    if (!out || !left || !right) {
        return false;
    }
    if (strcmp(left, "/") == 0) {
        return snprintf(out, out_len, "/%s", right) < (int)out_len;
    }
    return snprintf(out, out_len, "%s/%s", left, right) < (int)out_len;
}

static bool build_suffix_path_local(const char *path, const char *suffix, char *out, size_t out_len)
{
    size_t path_len = path ? strlen(path) : 0;
    size_t suffix_len = suffix ? strlen(suffix) : 0;
    if (!path || !suffix || !out || path_len + suffix_len + 1 > out_len) {
        return false;
    }
    memcpy(out, path, path_len);
    memcpy(out + path_len, suffix, suffix_len);
    out[path_len + suffix_len] = '\0';
    return true;
}

static bool normalize_rel_path(const char *input, char *out, size_t out_len)
{
    if (!input || !out || out_len == 0) {
        return false;
    }

    size_t src_len = strlen(input);
    char tmp[FILE_QUEUE_PATH_LEN];
    size_t write = 0;
    bool prev_slash = false;

    for (size_t i = 0; i < src_len && write + 1 < sizeof(tmp); ++i) {
        char ch = input[i];
        if (ch == '\\') {
            ch = '/';
        }
        if (ch == '\0') {
            break;
        }
        if (ch < 32) {
            return false;
        }
        if (ch == ':' || ch == '*' || ch == '?' || ch == '"' || ch == '<' || ch == '>' || ch == '|') {
            return false;
        }
        if (ch == '/') {
            if (write == 0 || prev_slash) {
                prev_slash = true;
                continue;
            }
            tmp[write++] = '/';
            prev_slash = true;
            continue;
        }
        prev_slash = false;
        tmp[write++] = ch;
    }

    while (write > 0 && tmp[write - 1] == '/') {
        --write;
    }
    if (write == 0 || write + 1 > out_len) {
        return false;
    }
    tmp[write] = '\0';

    if (strstr(tmp, "/./") || strstr(tmp, "../") || strcmp(tmp, ".") == 0 || strcmp(tmp, "..") == 0) {
        return false;
    }

    memcpy(out, tmp, write + 1);
    return true;
}

static esp_err_t ensure_dir_exists(const char *path)
{
    struct stat st;
    if (stat(path, &st) == 0) {
        return S_ISDIR(st.st_mode) ? ESP_OK : ESP_ERR_INVALID_STATE;
    }
    if (mkdir(path, 0775) == 0 || errno == EEXIST) {
        return ESP_OK;
    }
    return ESP_FAIL;
}

static esp_err_t ensure_parent_dirs(const char *full_path)
{
    char buf[FILE_QUEUE_PATH_LEN];
    if (!copy_string(buf, sizeof(buf), full_path)) {
        return ESP_ERR_INVALID_ARG;
    }

    for (char *p = buf + strlen(FILE_QUEUE_MOUNT_POINT) + 1; *p; ++p) {
        if (*p != '/') {
            continue;
        }
        *p = '\0';
        esp_err_t err = ensure_dir_exists(buf);
        *p = '/';
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

static esp_err_t ensure_parent_dirs_for_root(const char *full_path, const char *root_path)
{
    char buf[FILE_QUEUE_PATH_LEN];
    size_t root_len = root_path ? strlen(root_path) : 0;

    if (!full_path || !root_path || root_len == 0 || !copy_string(buf, sizeof(buf), full_path)) {
        return ESP_ERR_INVALID_ARG;
    }

    for (char *p = buf + root_len + 1; *p; ++p) {
        if (*p != '/') {
            continue;
        }
        *p = '\0';
        esp_err_t err = ensure_dir_exists(buf);
        *p = '/';
        if (err != ESP_OK) {
            return err;
        }
    }
    return ESP_OK;
}

static esp_err_t ensure_backend_ready_locked(void)
{
    if (s_queue.mounted) {
        return ESP_OK;
    }

    esp_vfs_fat_mount_config_t mount_cfg = {
        .format_if_mount_failed = false,
        .max_files = 8,
        .allocation_unit_size = 4096,
        .disk_status_check_enable = false,
        .use_one_fat = false,
    };

    wl_handle_t wl_handle = WL_INVALID_HANDLE;
    esp_err_t err = esp_vfs_fat_spiflash_mount_rw_wl(FILE_QUEUE_MOUNT_POINT,
                                                     FILE_QUEUE_PART_LABEL,
                                                     &mount_cfg,
                                                     &wl_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "queue backend mount failed: %s", esp_err_to_name(err));
        s_queue.status.initialized = false;
        s_queue.status.backend_ready = false;
        return err;
    }

    err = ensure_dir_exists(FILE_QUEUE_ROOT_DIR);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "queue root init failed: %s", esp_err_to_name(err));
        esp_vfs_fat_spiflash_unmount_rw_wl(FILE_QUEUE_MOUNT_POINT, wl_handle);
        s_queue.status.initialized = false;
        s_queue.status.backend_ready = false;
        return err;
    }

    s_queue.wl_handle = wl_handle;
    s_queue.mounted = true;
    s_queue.status.initialized = true;
    s_queue.status.backend_ready = true;
    return ESP_OK;
}

static esp_err_t scan_dir_locked(const char *abs_dir,
                                 const char *rel_dir,
                                 file_queue_item_t *out_items,
                                 size_t max_items,
                                 size_t *io_count,
                                 uint64_t *out_bytes)
{
    DIR *dir = opendir(abs_dir);
    if (!dir) {
        return errno == ENOENT ? ESP_OK : ESP_FAIL;
    }

    struct dirent *ent = NULL;
    while ((ent = readdir(dir)) != NULL) {
        if (should_skip_name(ent->d_name)) {
            continue;
        }

        char child_abs[FILE_QUEUE_PATH_LEN];
        char child_rel[FILE_QUEUE_PATH_LEN];
        if (!join_path(child_abs, sizeof(child_abs), abs_dir, ent->d_name)) {
            continue;
        }
        if (rel_dir[0] == '\0') {
            if (!copy_string(child_rel, sizeof(child_rel), ent->d_name)) {
                continue;
            }
        } else if (!join_path(child_rel, sizeof(child_rel), rel_dir, ent->d_name)) {
            continue;
        }

        struct stat st;
        if (stat(child_abs, &st) != 0) {
            continue;
        }

        if (S_ISDIR(st.st_mode)) {
            esp_err_t err = scan_dir_locked(child_abs, child_rel, out_items, max_items, io_count, out_bytes);
            if (err != ESP_OK) {
                closedir(dir);
                return err;
            }
            continue;
        }

        if (!S_ISREG(st.st_mode)) {
            continue;
        }

        if (out_bytes) {
            *out_bytes += (uint64_t)st.st_size;
        }
        if (out_items && io_count && *io_count < max_items) {
            file_queue_item_t *item = &out_items[*io_count];
            memset(item, 0, sizeof(*item));
            copy_string(item->name, sizeof(item->name), child_rel);
            copy_string(item->state, sizeof(item->state), "PENDING");
            item->size_bytes = (uint32_t)st.st_size;
            item->mtime = (uint64_t)st.st_mtime;
        }
        if (io_count) {
            (*io_count)++;
        }
    }

    closedir(dir);
    return ESP_OK;
}

static void refresh_status_locked(void)
{
    s_queue.status.pending_count = 0;
    s_queue.status.pending_bytes = 0;
    s_queue.status.failed_count = 0;
    s_queue.status.has_pending = false;

    if (!s_queue.mounted) {
        s_queue.status.initialized = false;
        s_queue.status.backend_ready = false;
        return;
    }

    size_t count = 0;
    uint64_t bytes = 0;
    if (scan_dir_locked(FILE_QUEUE_ROOT_DIR, "", NULL, 0, &count, &bytes) == ESP_OK) {
        s_queue.status.pending_count = (uint32_t)count;
        s_queue.status.pending_bytes = bytes;
        s_queue.status.has_pending = count > 0;
    }
    s_queue.status.initialized = true;
    s_queue.status.backend_ready = true;
}

static void apply_mtime_local(const char *path, time_t t)
{
    if (!path || t <= 0) {
        return;
    }
    struct utimbuf tb = {
        .actime = t,
        .modtime = t,
    };
    utime(path, &tb);
}

static esp_err_t replace_file_from_temp_local(const char *tmp_path, const char *full_path, bool target_exists)
{
    char bak_path[FILE_QUEUE_PATH_LEN];
    bool backup_made = false;

    if (!tmp_path || !full_path) {
        return ESP_ERR_INVALID_ARG;
    }
    if (target_exists) {
        if (!build_suffix_path_local(full_path, ".bak", bak_path, sizeof(bak_path))) {
            return ESP_ERR_INVALID_SIZE;
        }
        unlink(bak_path);
        if (rename(full_path, bak_path) != 0) {
            return ESP_FAIL;
        }
        backup_made = true;
    }
    if (rename(tmp_path, full_path) != 0) {
        if (backup_made) {
            rename(bak_path, full_path);
        }
        return ESP_FAIL;
    }
    if (backup_made) {
        unlink(bak_path);
    }
    return ESP_OK;
}

static esp_err_t copy_file_to_target(const char *src_path,
                                     const char *dst_path,
                                     time_t mtime,
                                     bool target_exists)
{
    char tmp_path[FILE_QUEUE_PATH_LEN];
    if (!build_suffix_path_local(dst_path, ".part", tmp_path, sizeof(tmp_path))) {
        return ESP_ERR_INVALID_SIZE;
    }
    unlink(tmp_path);

    FILE *src = fopen(src_path, "rb");
    if (!src) {
        return ESP_FAIL;
    }
    FILE *dst = fopen(tmp_path, "wb");
    if (!dst) {
        fclose(src);
        return ESP_FAIL;
    }

    uint8_t buf[4096];
    esp_err_t err = ESP_OK;
    size_t n = 0;
    while ((n = fread(buf, 1, sizeof(buf), src)) > 0) {
        if (fwrite(buf, 1, n, dst) != n) {
            err = ESP_FAIL;
            break;
        }
    }
    if (ferror(src)) {
        err = ESP_FAIL;
    }

    fclose(src);
    if (fclose(dst) != 0 && err == ESP_OK) {
        err = ESP_FAIL;
    }
    if (err != ESP_OK) {
        unlink(tmp_path);
        return err;
    }
    err = replace_file_from_temp_local(tmp_path, dst_path, target_exists);
    if (err == ESP_OK) {
        apply_mtime_local(dst_path, mtime);
    } else {
        unlink(tmp_path);
    }
    return err;
}

static esp_err_t sync_dir_locked(const char *abs_dir,
                                 const char *rel_dir,
                                 const char *sd_root,
                                 uint32_t *io_copied,
                                 uint32_t *io_failed)
{
    DIR *dir = opendir(abs_dir);
    if (!dir) {
        return errno == ENOENT ? ESP_OK : ESP_FAIL;
    }

    struct dirent *ent = NULL;
    esp_err_t overall = ESP_OK;
    while ((ent = readdir(dir)) != NULL) {
        if (should_skip_name(ent->d_name)) {
            continue;
        }

        char child_abs[FILE_QUEUE_PATH_LEN];
        char child_rel[FILE_QUEUE_PATH_LEN];
        if (!join_path(child_abs, sizeof(child_abs), abs_dir, ent->d_name)) {
            continue;
        }
        if (rel_dir[0] == '\0') {
            if (!copy_string(child_rel, sizeof(child_rel), ent->d_name)) {
                continue;
            }
        } else if (!join_path(child_rel, sizeof(child_rel), rel_dir, ent->d_name)) {
            continue;
        }

        struct stat st;
        if (stat(child_abs, &st) != 0) {
            continue;
        }

        if (S_ISDIR(st.st_mode)) {
            esp_err_t err = sync_dir_locked(child_abs, child_rel, sd_root, io_copied, io_failed);
            if (err != ESP_OK) {
                overall = err;
            }
            rmdir(child_abs);
            continue;
        }

        if (!S_ISREG(st.st_mode)) {
            continue;
        }

        char dst_path[FILE_QUEUE_PATH_LEN];
        if (!join_path(dst_path, sizeof(dst_path), sd_root, child_rel) ||
            ensure_parent_dirs_for_root(dst_path, sd_root) != ESP_OK)
        {
            overall = ESP_FAIL;
            if (io_failed) {
                (*io_failed)++;
            }
            continue;
        }

        struct stat dst_st;
        bool dst_exists = stat(dst_path, &dst_st) == 0;
        if (copy_file_to_target(child_abs, dst_path, st.st_mtime, dst_exists) != ESP_OK) {
            overall = ESP_FAIL;
            if (io_failed) {
                (*io_failed)++;
            }
            continue;
        }

        unlink(child_abs);
        if (io_copied) {
            (*io_copied)++;
        }
    }

    closedir(dir);
    return overall;
}

esp_err_t file_queue_init(void)
{
    esp_err_t err = ensure_mutex();
    if (err != ESP_OK) {
        return err;
    }

    queue_lock();
    err = ensure_backend_ready_locked();
    if (err == ESP_OK) {
        refresh_status_locked();
    }
    queue_unlock();
    return err;
}

void file_queue_deinit(void)
{
    if (!s_queue.mutex) {
        return;
    }

    queue_lock();
    if (s_queue.mounted) {
        esp_vfs_fat_spiflash_unmount_rw_wl(FILE_QUEUE_MOUNT_POINT, s_queue.wl_handle);
        s_queue.mounted = false;
        s_queue.wl_handle = WL_INVALID_HANDLE;
    }
    memset(&s_queue.status, 0, sizeof(s_queue.status));
    queue_unlock();

    vSemaphoreDelete(s_queue.mutex);
    s_queue.mutex = NULL;
}

void file_queue_get_status(file_queue_status_t *out_status)
{
    if (!out_status) {
        return;
    }

    memset(out_status, 0, sizeof(*out_status));
    if (file_queue_init() != ESP_OK) {
        return;
    }

    queue_lock();
    refresh_status_locked();
    *out_status = s_queue.status;
    queue_unlock();
}

size_t file_queue_get_items(file_queue_item_t *out_items, size_t max_items)
{
    if (out_items && max_items > 0) {
        memset(out_items, 0, sizeof(file_queue_item_t) * max_items);
    }
    if (file_queue_init() != ESP_OK) {
        return 0;
    }

    queue_lock();
    size_t count = 0;
    uint64_t bytes = 0;
    if (scan_dir_locked(FILE_QUEUE_ROOT_DIR, "", out_items, max_items, &count, &bytes) != ESP_OK) {
        count = 0;
    }
    s_queue.status.pending_count = (uint32_t)count;
    s_queue.status.pending_bytes = bytes;
    s_queue.status.has_pending = count > 0;
    queue_unlock();
    return count;
}

bool file_queue_has_pending(void)
{
    file_queue_status_t status = {0};
    file_queue_get_status(&status);
    return status.has_pending;
}

esp_err_t file_queue_prepare_upload(const char *rel_path,
                                    bool overwrite,
                                    char *out_full_path,
                                    size_t out_full_len,
                                    char *out_tmp_path,
                                    size_t out_tmp_len,
                                    bool *out_target_exists)
{
    char norm_rel[FILE_QUEUE_PATH_LEN];
    if (!normalize_rel_path(rel_path, norm_rel, sizeof(norm_rel))) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!out_full_path || !out_tmp_path) {
        return ESP_ERR_INVALID_ARG;
    }

    esp_err_t err = file_queue_init();
    if (err != ESP_OK) {
        return err;
    }

    queue_lock();
    if (!join_path(out_full_path, out_full_len, FILE_QUEUE_ROOT_DIR, norm_rel)) {
        queue_unlock();
        return ESP_ERR_INVALID_SIZE;
    }
    if (ensure_parent_dirs(out_full_path) != ESP_OK) {
        queue_unlock();
        return ESP_FAIL;
    }
    if (snprintf(out_tmp_path, out_tmp_len, "%s.part", out_full_path) >= (int)out_tmp_len) {
        queue_unlock();
        return ESP_ERR_INVALID_SIZE;
    }

    struct stat st;
    bool exists = stat(out_full_path, &st) == 0;
    if (exists && S_ISDIR(st.st_mode)) {
        queue_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    if (exists && !overwrite) {
        queue_unlock();
        return ESP_ERR_INVALID_STATE;
    }

    unlink(out_tmp_path);
    if (out_target_exists) {
        *out_target_exists = exists;
    }
    queue_unlock();
    return ESP_OK;
}

esp_err_t file_queue_delete(const char *rel_path)
{
    char norm_rel[FILE_QUEUE_PATH_LEN];
    char abs_path[FILE_QUEUE_PATH_LEN];

    if (!normalize_rel_path(rel_path, norm_rel, sizeof(norm_rel))) {
        return ESP_ERR_INVALID_ARG;
    }
    if (file_queue_init() != ESP_OK) {
        return ESP_FAIL;
    }

    queue_lock();
    if (!join_path(abs_path, sizeof(abs_path), FILE_QUEUE_ROOT_DIR, norm_rel)) {
        queue_unlock();
        return ESP_ERR_INVALID_SIZE;
    }

    struct stat st;
    if (stat(abs_path, &st) != 0) {
        queue_unlock();
        return ESP_ERR_NOT_FOUND;
    }
    if (!S_ISREG(st.st_mode)) {
        queue_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    if (unlink(abs_path) != 0) {
        queue_unlock();
        return ESP_FAIL;
    }

    refresh_status_locked();
    queue_unlock();
    return ESP_OK;
}

esp_err_t file_queue_sync_to_sd(uint32_t *out_copied, uint32_t *out_failed)
{
    if (out_copied) {
        *out_copied = 0;
    }
    if (out_failed) {
        *out_failed = 0;
    }
    if (!sdcard_is_mounted()) {
        return ESP_ERR_INVALID_STATE;
    }
    if (file_queue_init() != ESP_OK) {
        return ESP_FAIL;
    }

    queue_lock();
    s_queue.status.sync_in_progress = true;
    refresh_status_locked();

    uint32_t copied = 0;
    uint32_t failed = 0;
    const char *sd_root = sdcard_mount_point();
    esp_err_t err = sync_dir_locked(FILE_QUEUE_ROOT_DIR, "", sd_root, &copied, &failed);

    s_queue.status.sync_in_progress = false;
    refresh_status_locked();
    queue_unlock();

    if (out_copied) {
        *out_copied = copied;
    }
    if (out_failed) {
        *out_failed = failed;
    }
    if (err != ESP_OK || failed > 0) {
        return ESP_FAIL;
    }
    return ESP_OK;
}
