#include "file_queue.h"

#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <utime.h>

#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "wear_levelling.h"

#include "led_status.h"
#include "sdcard.h"

#define TAG "FILEQ"
#define FILE_QUEUE_MOUNT_POINT "/queuefs"
#define FILE_QUEUE_PART_LABEL "storage"
#define FILE_QUEUE_ROOT_DIR FILE_QUEUE_MOUNT_POINT "/inbox"
#define FILE_QUEUE_EXPORT_DIR FILE_QUEUE_MOUNT_POINT "/export"
#define FILE_QUEUE_MANIFEST_PATH FILE_QUEUE_MOUNT_POINT "/.sd_manifest"
#define FILE_QUEUE_MANIFEST_TMP FILE_QUEUE_MOUNT_POINT "/.sd_manifest.part"
#define FILE_QUEUE_DELETE_PATH FILE_QUEUE_MOUNT_POINT "/.delete_manifest"
#define FILE_QUEUE_DELETE_TMP FILE_QUEUE_MOUNT_POINT "/.delete_manifest.part"
#define FILE_QUEUE_DOWNLOAD_PATH FILE_QUEUE_MOUNT_POINT "/.download_manifest"
#define FILE_QUEUE_DOWNLOAD_TMP FILE_QUEUE_MOUNT_POINT "/.download_manifest.part"
#define FILE_QUEUE_RECENT_PATH FILE_QUEUE_MOUNT_POINT "/.recent_sync"
#define FILE_QUEUE_RECENT_TMP FILE_QUEUE_MOUNT_POINT "/.recent_sync.part"
#define FILE_QUEUE_RECENT_TTL_SEC 2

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

static bool normalize_dir_query(const char *input, char *out, size_t out_len)
{
    if (!out || out_len == 0) {
        return false;
    }
    if (!input || input[0] == '\0' || strcmp(input, "/") == 0) {
        if (out_len < 2) {
            return false;
        }
        strcpy(out, "/");
        return true;
    }
    return normalize_rel_path(input, out, out_len);
}

static bool manifest_is_immediate_child(const char *dir_path, const char *rel_path, char *out_name, size_t out_name_len)
{
    const char *tail = rel_path;
    if (!dir_path || !rel_path || !out_name || out_name_len == 0) {
        return false;
    }

    if (strcmp(dir_path, "/") != 0) {
        size_t dir_len = strlen(dir_path);
        if (strncmp(rel_path, dir_path, dir_len) != 0 || rel_path[dir_len] != '/') {
            return false;
        }
        tail = rel_path + dir_len + 1;
    }

    if (*tail == '\0' || strchr(tail, '/') != NULL) {
        return false;
    }
    return copy_string(out_name, out_name_len, tail);
}

static bool should_skip_queue_name(const char *name)
{
    return !name ||
           strcmp(name, ".") == 0 ||
           strcmp(name, "..") == 0 ||
           ends_with(name, ".part") ||
           ends_with(name, ".bak");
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

static void prune_empty_dirs_under(const char *root_path, const char *file_path)
{
    char buf[FILE_QUEUE_PATH_LEN];
    char *slash = NULL;

    if (!root_path || !file_path || !copy_string(buf, sizeof(buf), file_path)) {
        return;
    }

    slash = strrchr(buf, '/');
    while (slash && strcmp(buf, root_path) != 0) {
        *slash = '\0';
        if (rmdir(buf) != 0) {
            break;
        }
        slash = strrchr(buf, '/');
    }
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
    err = ensure_dir_exists(FILE_QUEUE_EXPORT_DIR);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "queue export init failed: %s", esp_err_to_name(err));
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

static bool manifest_write_line(FILE *fp, char type, uint64_t size_bytes, uint64_t mtime, const char *rel_path)
{
    if (!fp || !rel_path) {
        return false;
    }
    return fprintf(fp, "%c\t%llu\t%llu\t%s\n",
                   type,
                   (unsigned long long)size_bytes,
                   (unsigned long long)mtime,
                   rel_path) > 0;
}

static bool manifest_parse_line(char *line,
                                char *out_type,
                                uint64_t *out_size,
                                uint64_t *out_mtime,
                                char *out_rel_path,
                                size_t out_rel_len)
{
    char *type_tok = NULL;
    char *size_tok = NULL;
    char *mtime_tok = NULL;
    char *path_tok = NULL;
    char *saveptr = NULL;

    if (!line || !out_type || !out_size || !out_mtime || !out_rel_path || out_rel_len == 0) {
        return false;
    }

    type_tok = strtok_r(line, "\t\r\n", &saveptr);
    size_tok = strtok_r(NULL, "\t\r\n", &saveptr);
    mtime_tok = strtok_r(NULL, "\t\r\n", &saveptr);
    path_tok = strtok_r(NULL, "\r\n", &saveptr);
    if (!type_tok || !size_tok || !mtime_tok || !path_tok || type_tok[1] != '\0') {
        return false;
    }

    *out_type = type_tok[0];
    *out_size = strtoull(size_tok, NULL, 10);
    *out_mtime = strtoull(mtime_tok, NULL, 10);
    return copy_string(out_rel_path, out_rel_len, path_tok);
}

static bool delete_write_line(FILE *fp, uint64_t queued_at, const char *rel_path)
{
    if (!fp || !rel_path) {
        return false;
    }
    return fprintf(fp, "%llu\t%s\n",
                   (unsigned long long)queued_at,
                   rel_path) > 0;
}

static bool delete_parse_line(char *line, uint64_t *out_queued_at, char *out_rel_path, size_t out_rel_len)
{
    char *ts_tok = NULL;
    char *path_tok = NULL;
    char *saveptr = NULL;

    if (!line || !out_queued_at || !out_rel_path || out_rel_len == 0) {
        return false;
    }

    ts_tok = strtok_r(line, "\t\r\n", &saveptr);
    path_tok = strtok_r(NULL, "\r\n", &saveptr);
    if (!ts_tok || !path_tok) {
        return false;
    }

    *out_queued_at = strtoull(ts_tok, NULL, 10);
    return copy_string(out_rel_path, out_rel_len, path_tok);
}

static bool recent_write_line(FILE *fp, uint64_t synced_at, const char *rel_path)
{
    if (!fp || !rel_path) {
        return false;
    }
    return fprintf(fp, "%llu\t%s\n",
                   (unsigned long long)synced_at,
                   rel_path) > 0;
}

static bool recent_parse_line(char *line, uint64_t *out_synced_at, char *out_rel_path, size_t out_rel_len)
{
    return delete_parse_line(line, out_synced_at, out_rel_path, out_rel_len);
}

static bool download_write_line(FILE *fp, uint64_t queued_at, const char *rel_path)
{
    return delete_write_line(fp, queued_at, rel_path);
}

static bool download_parse_line(char *line, uint64_t *out_queued_at, char *out_rel_path, size_t out_rel_len)
{
    return delete_parse_line(line, out_queued_at, out_rel_path, out_rel_len);
}

static bool recent_entry_is_fresh(uint64_t synced_at)
{
    time_t now = time(NULL);
    if (synced_at == 0 || now <= 0) {
        return false;
    }
    if ((uint64_t)now < synced_at) {
        return true;
    }
    return ((uint64_t)now - synced_at) <= FILE_QUEUE_RECENT_TTL_SEC;
}

static bool recent_contains_locked(const char *rel_path)
{
    FILE *fp = NULL;
    char line[FILE_QUEUE_PATH_LEN + 64];
    bool found = false;

    if (!rel_path) {
        return false;
    }

    fp = fopen(FILE_QUEUE_RECENT_PATH, "rb");
    if (!fp) {
        return false;
    }

    while (fgets(line, sizeof(line), fp) != NULL) {
        uint64_t synced_at = 0;
        char existing[FILE_QUEUE_PATH_LEN];
        if (!recent_parse_line(line, &synced_at, existing, sizeof(existing))) {
            continue;
        }
        if (strcmp(existing, rel_path) == 0 && recent_entry_is_fresh(synced_at)) {
            found = true;
            break;
        }
    }

    fclose(fp);
    return found;
}

static esp_err_t scan_state_dir_locked(const char *abs_dir,
                                       const char *rel_dir,
                                       const char *state_name,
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
        if (should_skip_queue_name(ent->d_name)) {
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
            esp_err_t err = scan_state_dir_locked(child_abs, child_rel, state_name, out_items, max_items, io_count, out_bytes);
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
            copy_string(item->state, sizeof(item->state), state_name ? state_name : "PENDING");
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

static size_t scan_delete_manifest_locked(file_queue_item_t *out_items, size_t max_items, size_t start_index)
{
    FILE *fp = fopen(FILE_QUEUE_DELETE_PATH, "rb");
    char line[FILE_QUEUE_PATH_LEN + 64];
    size_t count = start_index;

    if (!fp) {
        return count;
    }

    while (fgets(line, sizeof(line), fp) != NULL) {
        uint64_t queued_at = 0;
        char rel_path[FILE_QUEUE_PATH_LEN];
        if (!delete_parse_line(line, &queued_at, rel_path, sizeof(rel_path))) {
            continue;
        }
        if (out_items && count < max_items) {
            file_queue_item_t *item = &out_items[count];
            memset(item, 0, sizeof(*item));
            copy_string(item->name, sizeof(item->name), rel_path);
            copy_string(item->state, sizeof(item->state), "DELETE");
            item->size_bytes = 0;
            item->mtime = queued_at;
        }
        count++;
    }

    fclose(fp);
    return count;
}

static size_t scan_download_manifest_locked(file_queue_item_t *out_items, size_t max_items, size_t start_index)
{
    FILE *fp = fopen(FILE_QUEUE_DOWNLOAD_PATH, "rb");
    char line[FILE_QUEUE_PATH_LEN + 64];
    size_t count = start_index;

    if (!fp) {
        return count;
    }

    while (fgets(line, sizeof(line), fp) != NULL) {
        uint64_t queued_at = 0;
        char rel_path[FILE_QUEUE_PATH_LEN];
        if (!download_parse_line(line, &queued_at, rel_path, sizeof(rel_path))) {
            continue;
        }
        if (out_items && count < max_items) {
            file_queue_item_t *item = &out_items[count];
            memset(item, 0, sizeof(*item));
            copy_string(item->name, sizeof(item->name), rel_path);
            copy_string(item->state, sizeof(item->state), "DOWNLOAD");
            item->size_bytes = 0;
            item->mtime = queued_at;
        }
        count++;
    }

    fclose(fp);
    return count;
}

static void refresh_status_locked(void)
{
    size_t upload_count = 0;
    size_t total_count = 0;
    uint64_t upload_bytes = 0;
    uint64_t export_bytes = 0;

    s_queue.status.pending_count = 0;
    s_queue.status.pending_bytes = 0;
    s_queue.status.has_pending = false;

    if (!s_queue.mounted) {
        s_queue.status.initialized = false;
        s_queue.status.backend_ready = false;
        led_status_set_queue(false, false);
        return;
    }

    if (scan_state_dir_locked(FILE_QUEUE_ROOT_DIR, "", "PENDING", NULL, 0, &upload_count, &upload_bytes) != ESP_OK) {
        upload_count = 0;
        upload_bytes = 0;
    }
    total_count = scan_delete_manifest_locked(NULL, 0, upload_count);
    total_count = scan_download_manifest_locked(NULL, 0, total_count);
    if (scan_state_dir_locked(FILE_QUEUE_EXPORT_DIR, "", "READY", NULL, 0, &total_count, &export_bytes) != ESP_OK) {
        export_bytes = 0;
    }

    s_queue.status.pending_count = (uint32_t)total_count;
    s_queue.status.pending_bytes = upload_bytes + export_bytes;
    s_queue.status.has_pending = total_count > 0;
    s_queue.status.initialized = true;
    s_queue.status.backend_ready = true;
    led_status_set_queue(s_queue.status.has_pending, s_queue.status.sync_in_progress);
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

static esp_err_t scan_sd_dir_to_manifest(FILE *fp, const char *abs_dir, const char *rel_dir)
{
    DIR *dir = opendir(abs_dir);
    if (!dir) {
        return errno == ENOENT ? ESP_OK : ESP_FAIL;
    }

    struct dirent *ent = NULL;
    esp_err_t overall = ESP_OK;
    while ((ent = readdir(dir)) != NULL) {
        char child_abs[FILE_QUEUE_PATH_LEN];
        char child_rel[FILE_QUEUE_PATH_LEN];
        struct stat st;

        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
            continue;
        }
        if (!join_path(child_abs, sizeof(child_abs), abs_dir, ent->d_name)) {
            overall = ESP_ERR_INVALID_SIZE;
            continue;
        }
        if (rel_dir[0] == '\0') {
            if (!copy_string(child_rel, sizeof(child_rel), ent->d_name)) {
                overall = ESP_ERR_INVALID_SIZE;
                continue;
            }
        } else if (!join_path(child_rel, sizeof(child_rel), rel_dir, ent->d_name)) {
            overall = ESP_ERR_INVALID_SIZE;
            continue;
        }
        if (stat(child_abs, &st) != 0) {
            overall = ESP_FAIL;
            continue;
        }

        if (S_ISDIR(st.st_mode)) {
            if (!manifest_write_line(fp, 'D', 0, (uint64_t)st.st_mtime, child_rel)) {
                overall = ESP_FAIL;
                continue;
            }
            if (scan_sd_dir_to_manifest(fp, child_abs, child_rel) != ESP_OK) {
                overall = ESP_FAIL;
            }
        } else if (S_ISREG(st.st_mode)) {
            if (!manifest_write_line(fp, 'F', (uint64_t)st.st_size, (uint64_t)st.st_mtime, child_rel)) {
                overall = ESP_FAIL;
            }
        }
    }

    closedir(dir);
    return overall;
}

static esp_err_t rebuild_manifest_from_sd_locked(void)
{
    FILE *fp = NULL;
    esp_err_t err = ESP_OK;

    if (!sdcard_is_mounted()) {
        return ESP_ERR_INVALID_STATE;
    }

    unlink(FILE_QUEUE_MANIFEST_TMP);
    fp = fopen(FILE_QUEUE_MANIFEST_TMP, "wb");
    if (!fp) {
        return ESP_FAIL;
    }

    err = scan_sd_dir_to_manifest(fp, sdcard_mount_point(), "");
    if (fclose(fp) != 0 && err == ESP_OK) {
        err = ESP_FAIL;
    }
    if (err != ESP_OK) {
        unlink(FILE_QUEUE_MANIFEST_TMP);
        return err;
    }

    unlink(FILE_QUEUE_MANIFEST_PATH);
    if (rename(FILE_QUEUE_MANIFEST_TMP, FILE_QUEUE_MANIFEST_PATH) != 0) {
        unlink(FILE_QUEUE_MANIFEST_TMP);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static bool delete_manifest_contains_locked(const char *rel_path)
{
    FILE *fp = fopen(FILE_QUEUE_DELETE_PATH, "rb");
    char line[FILE_QUEUE_PATH_LEN + 64];

    if (!fp) {
        return false;
    }
    while (fgets(line, sizeof(line), fp) != NULL) {
        uint64_t queued_at = 0;
        char existing[FILE_QUEUE_PATH_LEN];
        if (delete_parse_line(line, &queued_at, existing, sizeof(existing)) && strcmp(existing, rel_path) == 0) {
            fclose(fp);
            return true;
        }
    }
    fclose(fp);
    return false;
}

static esp_err_t append_delete_manifest_locked(const char *rel_path)
{
    FILE *fp = NULL;
    time_t now = time(NULL);

    if (delete_manifest_contains_locked(rel_path)) {
        return ESP_OK;
    }

    fp = fopen(FILE_QUEUE_DELETE_PATH, "ab");
    if (!fp) {
        return ESP_FAIL;
    }
    if (!delete_write_line(fp, (uint64_t)now, rel_path)) {
        fclose(fp);
        return ESP_FAIL;
    }
    if (fclose(fp) != 0) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t remove_delete_manifest_entry_locked(const char *rel_path)
{
    FILE *src = fopen(FILE_QUEUE_DELETE_PATH, "rb");
    FILE *dst = NULL;
    char line[FILE_QUEUE_PATH_LEN + 64];
    bool found = false;
    esp_err_t err = ESP_OK;

    if (!src) {
        return ESP_ERR_NOT_FOUND;
    }
    unlink(FILE_QUEUE_DELETE_TMP);
    dst = fopen(FILE_QUEUE_DELETE_TMP, "wb");
    if (!dst) {
        fclose(src);
        return ESP_FAIL;
    }

    while (fgets(line, sizeof(line), src) != NULL) {
        char parse_buf[FILE_QUEUE_PATH_LEN + 64];
        uint64_t queued_at = 0;
        char existing[FILE_QUEUE_PATH_LEN];

        if (!copy_string(parse_buf, sizeof(parse_buf), line) ||
            !delete_parse_line(parse_buf, &queued_at, existing, sizeof(existing))) {
            if (fputs(line, dst) == EOF) {
                err = ESP_FAIL;
            }
            continue;
        }

        if (strcmp(existing, rel_path) == 0) {
            found = true;
            continue;
        }
        if (!delete_write_line(dst, queued_at, existing)) {
            err = ESP_FAIL;
        }
    }

    fclose(src);
    if (fclose(dst) != 0 && err == ESP_OK) {
        err = ESP_FAIL;
    }
    if (!found && err == ESP_OK) {
        unlink(FILE_QUEUE_DELETE_TMP);
        return ESP_ERR_NOT_FOUND;
    }
    if (err != ESP_OK) {
        unlink(FILE_QUEUE_DELETE_TMP);
        return err;
    }
    unlink(FILE_QUEUE_DELETE_PATH);
    if (rename(FILE_QUEUE_DELETE_TMP, FILE_QUEUE_DELETE_PATH) != 0) {
        unlink(FILE_QUEUE_DELETE_TMP);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static bool download_manifest_contains_locked(const char *rel_path)
{
    FILE *fp = fopen(FILE_QUEUE_DOWNLOAD_PATH, "rb");
    char line[FILE_QUEUE_PATH_LEN + 64];

    if (!fp) {
        return false;
    }
    while (fgets(line, sizeof(line), fp) != NULL) {
        uint64_t queued_at = 0;
        char existing[FILE_QUEUE_PATH_LEN];
        if (download_parse_line(line, &queued_at, existing, sizeof(existing)) && strcmp(existing, rel_path) == 0) {
            fclose(fp);
            return true;
        }
    }
    fclose(fp);
    return false;
}

static esp_err_t append_download_manifest_locked(const char *rel_path)
{
    FILE *fp = NULL;
    time_t now = time(NULL);

    if (download_manifest_contains_locked(rel_path)) {
        return ESP_OK;
    }

    fp = fopen(FILE_QUEUE_DOWNLOAD_PATH, "ab");
    if (!fp) {
        return ESP_FAIL;
    }
    if (!download_write_line(fp, (uint64_t)now, rel_path)) {
        fclose(fp);
        return ESP_FAIL;
    }
    if (fclose(fp) != 0) {
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t remove_download_manifest_entry_locked(const char *rel_path)
{
    FILE *src = fopen(FILE_QUEUE_DOWNLOAD_PATH, "rb");
    FILE *dst = NULL;
    char line[FILE_QUEUE_PATH_LEN + 64];
    bool found = false;
    esp_err_t err = ESP_OK;

    if (!src) {
        return ESP_ERR_NOT_FOUND;
    }
    unlink(FILE_QUEUE_DOWNLOAD_TMP);
    dst = fopen(FILE_QUEUE_DOWNLOAD_TMP, "wb");
    if (!dst) {
        fclose(src);
        return ESP_FAIL;
    }

    while (fgets(line, sizeof(line), src) != NULL) {
        char parse_buf[FILE_QUEUE_PATH_LEN + 64];
        uint64_t queued_at = 0;
        char existing[FILE_QUEUE_PATH_LEN];

        if (!copy_string(parse_buf, sizeof(parse_buf), line) ||
            !download_parse_line(parse_buf, &queued_at, existing, sizeof(existing))) {
            if (fputs(line, dst) == EOF) {
                err = ESP_FAIL;
            }
            continue;
        }

        if (strcmp(existing, rel_path) == 0) {
            found = true;
            continue;
        }
        if (!download_write_line(dst, queued_at, existing)) {
            err = ESP_FAIL;
        }
    }

    fclose(src);
    if (fclose(dst) != 0 && err == ESP_OK) {
        err = ESP_FAIL;
    }
    if (!found && err == ESP_OK) {
        unlink(FILE_QUEUE_DOWNLOAD_TMP);
        return ESP_ERR_NOT_FOUND;
    }
    if (err != ESP_OK) {
        unlink(FILE_QUEUE_DOWNLOAD_TMP);
        return err;
    }
    unlink(FILE_QUEUE_DOWNLOAD_PATH);
    if (rename(FILE_QUEUE_DOWNLOAD_TMP, FILE_QUEUE_DOWNLOAD_PATH) != 0) {
        unlink(FILE_QUEUE_DOWNLOAD_TMP);
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t remove_export_file_locked(const char *rel_path)
{
    char full_path[FILE_QUEUE_PATH_LEN];
    struct stat st;

    if (!join_path(full_path, sizeof(full_path), FILE_QUEUE_EXPORT_DIR, rel_path)) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (stat(full_path, &st) != 0) {
        return ESP_ERR_NOT_FOUND;
    }
    if (!S_ISREG(st.st_mode)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (unlink(full_path) != 0) {
        return ESP_FAIL;
    }
    prune_empty_dirs_under(FILE_QUEUE_EXPORT_DIR, full_path);
    return ESP_OK;
}

static esp_err_t apply_delete_manifest_locked(const char *sd_root, uint32_t *io_deleted, uint32_t *io_failed)
{
    FILE *src = fopen(FILE_QUEUE_DELETE_PATH, "rb");
    FILE *dst = NULL;
    char line[FILE_QUEUE_PATH_LEN + 64];
    esp_err_t overall = ESP_OK;

    if (!src) {
        return ESP_OK;
    }

    unlink(FILE_QUEUE_DELETE_TMP);
    dst = fopen(FILE_QUEUE_DELETE_TMP, "wb");
    if (!dst) {
        fclose(src);
        return ESP_FAIL;
    }

    while (fgets(line, sizeof(line), src) != NULL) {
        uint64_t queued_at = 0;
        char rel_path[FILE_QUEUE_PATH_LEN];
        char full_path[FILE_QUEUE_PATH_LEN];
        char parse_buf[FILE_QUEUE_PATH_LEN + 64];

        if (!copy_string(parse_buf, sizeof(parse_buf), line) ||
            !delete_parse_line(parse_buf, &queued_at, rel_path, sizeof(rel_path)) ||
            !join_path(full_path, sizeof(full_path), sd_root, rel_path)) {
            overall = ESP_FAIL;
            if (io_failed) {
                (*io_failed)++;
            }
            continue;
        }

        if (unlink(full_path) == 0 || errno == ENOENT) {
            if (io_deleted) {
                (*io_deleted)++;
            }
            continue;
        }

        overall = ESP_FAIL;
        if (io_failed) {
            (*io_failed)++;
        }
        if (!delete_write_line(dst, queued_at, rel_path)) {
            overall = ESP_FAIL;
        }
    }

    fclose(src);
    fclose(dst);
    unlink(FILE_QUEUE_DELETE_PATH);
    if (rename(FILE_QUEUE_DELETE_TMP, FILE_QUEUE_DELETE_PATH) != 0) {
        unlink(FILE_QUEUE_DELETE_TMP);
        return ESP_FAIL;
    }
    return overall;
}

static esp_err_t sync_download_manifest_locked(const char *sd_root, uint32_t *io_ready, uint32_t *io_failed)
{
    FILE *src = fopen(FILE_QUEUE_DOWNLOAD_PATH, "rb");
    FILE *dst = NULL;
    char line[FILE_QUEUE_PATH_LEN + 64];
    esp_err_t overall = ESP_OK;

    if (!src) {
        return ESP_OK;
    }

    unlink(FILE_QUEUE_DOWNLOAD_TMP);
    dst = fopen(FILE_QUEUE_DOWNLOAD_TMP, "wb");
    if (!dst) {
        fclose(src);
        return ESP_FAIL;
    }

    while (fgets(line, sizeof(line), src) != NULL) {
        uint64_t queued_at = 0;
        char rel_path[FILE_QUEUE_PATH_LEN];
        char parse_buf[FILE_QUEUE_PATH_LEN + 64];
        char src_path[FILE_QUEUE_PATH_LEN];
        char dst_path[FILE_QUEUE_PATH_LEN];
        struct stat st;
        bool keep_entry = false;

        if (!copy_string(parse_buf, sizeof(parse_buf), line) ||
            !download_parse_line(parse_buf, &queued_at, rel_path, sizeof(rel_path)) ||
            !join_path(src_path, sizeof(src_path), sd_root, rel_path) ||
            !join_path(dst_path, sizeof(dst_path), FILE_QUEUE_EXPORT_DIR, rel_path)) {
            overall = ESP_FAIL;
            keep_entry = true;
        } else if (stat(src_path, &st) != 0 || !S_ISREG(st.st_mode)) {
            overall = ESP_FAIL;
            keep_entry = true;
        } else if (ensure_parent_dirs_for_root(dst_path, FILE_QUEUE_EXPORT_DIR) != ESP_OK) {
            overall = ESP_FAIL;
            keep_entry = true;
        } else {
            struct stat dst_st;
            bool dst_exists = stat(dst_path, &dst_st) == 0;
            if (copy_file_to_target(src_path, dst_path, st.st_mtime, dst_exists) != ESP_OK) {
                overall = ESP_FAIL;
                keep_entry = true;
            }
        }

        if (keep_entry) {
            if (io_failed) {
                (*io_failed)++;
            }
            if (!download_write_line(dst, queued_at, rel_path)) {
                overall = ESP_FAIL;
            }
            continue;
        }

        if (io_ready) {
            (*io_ready)++;
        }
    }

    fclose(src);
    if (fclose(dst) != 0 && overall == ESP_OK) {
        overall = ESP_FAIL;
    }
    unlink(FILE_QUEUE_DOWNLOAD_PATH);
    if (rename(FILE_QUEUE_DOWNLOAD_TMP, FILE_QUEUE_DOWNLOAD_PATH) != 0) {
        unlink(FILE_QUEUE_DOWNLOAD_TMP);
        return ESP_FAIL;
    }
    return overall;
}

static esp_err_t sync_upload_dir_locked(const char *abs_dir,
                                        const char *rel_dir,
                                        const char *sd_root,
                                        FILE *recent_fp,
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
        if (should_skip_queue_name(ent->d_name)) {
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
            esp_err_t err = sync_upload_dir_locked(child_abs, child_rel, sd_root, recent_fp, io_copied, io_failed);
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
            ensure_parent_dirs_for_root(dst_path, sd_root) != ESP_OK) {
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
        prune_empty_dirs_under(FILE_QUEUE_ROOT_DIR, child_abs);
        if (recent_fp && !recent_write_line(recent_fp, (uint64_t)time(NULL), child_rel)) {
            overall = ESP_FAIL;
        }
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
    led_status_set_queue(false, false);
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
    size_t upload_count = 0;
    uint64_t upload_bytes = 0;
    uint64_t export_bytes = 0;
    size_t total_count = 0;

    if (out_items && max_items > 0) {
        memset(out_items, 0, sizeof(file_queue_item_t) * max_items);
    }
    if (file_queue_init() != ESP_OK) {
        return 0;
    }

    queue_lock();
    if (scan_state_dir_locked(FILE_QUEUE_ROOT_DIR, "", "PENDING", out_items, max_items, &upload_count, &upload_bytes) != ESP_OK) {
        upload_count = 0;
        upload_bytes = 0;
    }
    total_count = scan_delete_manifest_locked(out_items, max_items, upload_count);
    total_count = scan_download_manifest_locked(out_items, max_items, total_count);
    if (scan_state_dir_locked(FILE_QUEUE_EXPORT_DIR, "", "READY", out_items, max_items, &total_count, &export_bytes) != ESP_OK) {
        export_bytes = 0;
    }
    s_queue.status.pending_count = (uint32_t)total_count;
    s_queue.status.pending_bytes = upload_bytes + export_bytes;
    s_queue.status.has_pending = total_count > 0;
    queue_unlock();
    return total_count;
}

bool file_queue_has_pending(void)
{
    file_queue_status_t status = {0};
    file_queue_get_status(&status);
    return status.has_pending;
}

esp_err_t file_queue_prepare_boot_manifest(void)
{
    esp_err_t err = ESP_OK;

    if (sdcard_is_mounted()) {
        return file_queue_refresh_manifest_from_sd();
    }

    sdcard_set_mode(SDCARD_MODE_APP);
    err = sdcard_mount();
    if (err != ESP_OK) {
        sdcard_set_mode(SDCARD_MODE_USB);
        return err;
    }

    err = file_queue_refresh_manifest_from_sd();
    if (sdcard_unmount() != ESP_OK) {
        ESP_LOGW(TAG, "boot manifest unmount failed");
    }
    sdcard_set_mode(SDCARD_MODE_USB);
    return err;
}

esp_err_t file_queue_refresh_manifest_from_sd(void)
{
    esp_err_t err = file_queue_init();
    if (err != ESP_OK) {
        return err;
    }
    if (!sdcard_is_mounted()) {
        return ESP_ERR_INVALID_STATE;
    }

    queue_lock();
    err = rebuild_manifest_from_sd_locked();
    queue_unlock();
    return err;
}

size_t file_queue_list_manifest_dir(const char *rel_path,
                                    file_queue_fs_item_t *out_items,
                                    size_t max_items,
                                    bool *out_complete)
{
    FILE *fp = NULL;
    char query_dir[FILE_QUEUE_PATH_LEN];
    char line[FILE_QUEUE_PATH_LEN + 64];
    size_t count = 0;
    bool complete = true;

    if (out_complete) {
        *out_complete = true;
    }
    if (out_items && max_items > 0) {
        memset(out_items, 0, sizeof(file_queue_fs_item_t) * max_items);
    }
    if (!normalize_dir_query(rel_path, query_dir, sizeof(query_dir))) {
        if (out_complete) {
            *out_complete = false;
        }
        return 0;
    }
    if (file_queue_init() != ESP_OK) {
        if (out_complete) {
            *out_complete = false;
        }
        return 0;
    }

    queue_lock();
    fp = fopen(FILE_QUEUE_MANIFEST_PATH, "rb");
    if (!fp) {
        queue_unlock();
        if (out_complete) {
            *out_complete = false;
        }
        return 0;
    }

    while (fgets(line, sizeof(line), fp) != NULL) {
        char parse_buf[FILE_QUEUE_PATH_LEN + 64];
        char type = '\0';
        uint64_t size_bytes = 0;
        uint64_t mtime = 0;
        char entry_rel[FILE_QUEUE_PATH_LEN];
        char child_name[FILE_QUEUE_PATH_LEN];

        if (!copy_string(parse_buf, sizeof(parse_buf), line) ||
            !manifest_parse_line(parse_buf, &type, &size_bytes, &mtime, entry_rel, sizeof(entry_rel)) ||
            !manifest_is_immediate_child(query_dir, entry_rel, child_name, sizeof(child_name))) {
            continue;
        }

        if (out_items && count < max_items) {
            file_queue_fs_item_t *item = &out_items[count];
            memset(item, 0, sizeof(*item));
            copy_string(item->name, sizeof(item->name), child_name);
            item->is_dir = (type == 'D');
            item->size_bytes = item->is_dir ? 0U : (uint32_t)size_bytes;
            item->mtime = mtime;
            item->recent = (type == 'F') ? recent_contains_locked(entry_rel) : false;
        } else if (out_items) {
            complete = false;
        }
        count++;
    }

    fclose(fp);
    queue_unlock();

    if (out_complete) {
        *out_complete = complete;
    }
    return out_items && count > max_items ? max_items : count;
}

bool file_queue_is_recent_sync_path(const char *rel_path)
{
    char norm_rel[FILE_QUEUE_PATH_LEN];
    bool found = false;

    if (!normalize_rel_path(rel_path, norm_rel, sizeof(norm_rel))) {
        return false;
    }
    if (file_queue_init() != ESP_OK) {
        return false;
    }

    queue_lock();
    found = recent_contains_locked(norm_rel);
    queue_unlock();
    return found;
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

esp_err_t file_queue_stage_delete(const char *rel_path)
{
    char norm_rel[FILE_QUEUE_PATH_LEN];
    esp_err_t err = ESP_OK;

    if (!normalize_rel_path(rel_path, norm_rel, sizeof(norm_rel))) {
        return ESP_ERR_INVALID_ARG;
    }
    err = file_queue_init();
    if (err != ESP_OK) {
        return err;
    }

    queue_lock();
    err = append_delete_manifest_locked(norm_rel);
    refresh_status_locked();
    queue_unlock();
    return err;
}

esp_err_t file_queue_stage_download(const char *rel_path)
{
    char norm_rel[FILE_QUEUE_PATH_LEN];
    char export_path[FILE_QUEUE_PATH_LEN];
    esp_err_t err = ESP_OK;

    if (!normalize_rel_path(rel_path, norm_rel, sizeof(norm_rel))) {
        return ESP_ERR_INVALID_ARG;
    }
    err = file_queue_init();
    if (err != ESP_OK) {
        return err;
    }

    queue_lock();
    if (join_path(export_path, sizeof(export_path), FILE_QUEUE_EXPORT_DIR, norm_rel)) {
        struct stat st;
        if (stat(export_path, &st) == 0 && S_ISREG(st.st_mode)) {
            refresh_status_locked();
            queue_unlock();
            return ESP_OK;
        }
    }
    err = append_download_manifest_locked(norm_rel);
    refresh_status_locked();
    queue_unlock();
    return err;
}

esp_err_t file_queue_prepare_export_download(const char *rel_path,
                                            char *out_full_path,
                                            size_t out_full_len,
                                            uint64_t *out_size,
                                            uint64_t *out_mtime)
{
    char norm_rel[FILE_QUEUE_PATH_LEN];
    struct stat st;

    if (!out_full_path || !normalize_rel_path(rel_path, norm_rel, sizeof(norm_rel))) {
        return ESP_ERR_INVALID_ARG;
    }
    if (file_queue_init() != ESP_OK) {
        return ESP_FAIL;
    }

    queue_lock();
    if (!join_path(out_full_path, out_full_len, FILE_QUEUE_EXPORT_DIR, norm_rel)) {
        queue_unlock();
        return ESP_ERR_INVALID_SIZE;
    }
    if (stat(out_full_path, &st) != 0) {
        queue_unlock();
        return ESP_ERR_NOT_FOUND;
    }
    if (!S_ISREG(st.st_mode)) {
        queue_unlock();
        return ESP_ERR_INVALID_STATE;
    }
    if (out_size) {
        *out_size = (uint64_t)st.st_size;
    }
    if (out_mtime) {
        *out_mtime = (uint64_t)st.st_mtime;
    }
    queue_unlock();
    return ESP_OK;
}

esp_err_t file_queue_delete(const char *rel_path, const char *state)
{
    char norm_rel[FILE_QUEUE_PATH_LEN];
    char abs_path[FILE_QUEUE_PATH_LEN];
    bool prefer_delete = state && strcmp(state, "DELETE") == 0;
    bool prefer_download = state && strcmp(state, "DOWNLOAD") == 0;
    bool prefer_ready = state && strcmp(state, "READY") == 0;
    esp_err_t err = ESP_OK;

    if (!normalize_rel_path(rel_path, norm_rel, sizeof(norm_rel))) {
        return ESP_ERR_INVALID_ARG;
    }
    if (file_queue_init() != ESP_OK) {
        return ESP_FAIL;
    }

    queue_lock();

    if (prefer_ready) {
        err = remove_export_file_locked(norm_rel);
        if (err == ESP_OK) {
            refresh_status_locked();
        }
        queue_unlock();
        return err;
    }

    if (prefer_download) {
        err = remove_download_manifest_entry_locked(norm_rel);
        if (err == ESP_OK) {
            refresh_status_locked();
        }
        queue_unlock();
        return err;
    }

    if (!prefer_delete) {
        if (!join_path(abs_path, sizeof(abs_path), FILE_QUEUE_ROOT_DIR, norm_rel)) {
            queue_unlock();
            return ESP_ERR_INVALID_SIZE;
        }

        struct stat st;
        if (stat(abs_path, &st) == 0) {
            if (!S_ISREG(st.st_mode)) {
                queue_unlock();
                return ESP_ERR_INVALID_STATE;
            }
            if (unlink(abs_path) != 0) {
                queue_unlock();
                return ESP_FAIL;
            }
            prune_empty_dirs_under(FILE_QUEUE_ROOT_DIR, abs_path);
            refresh_status_locked();
            queue_unlock();
            return ESP_OK;
        }
    }

    err = remove_delete_manifest_entry_locked(norm_rel);
    if (err == ESP_OK) {
        refresh_status_locked();
        queue_unlock();
        return ESP_OK;
    }
    if (err != ESP_ERR_NOT_FOUND) {
        queue_unlock();
        return err;
    }

    err = remove_download_manifest_entry_locked(norm_rel);
    if (err == ESP_OK) {
        refresh_status_locked();
        queue_unlock();
        return ESP_OK;
    }
    if (err != ESP_ERR_NOT_FOUND) {
        queue_unlock();
        return err;
    }

    err = remove_export_file_locked(norm_rel);
    if (err == ESP_OK) {
        refresh_status_locked();
    }
    queue_unlock();
    return err;
}

esp_err_t file_queue_sync_to_sd(uint32_t *out_copied, uint32_t *out_failed)
{
    uint32_t copied = 0;
    uint32_t failed = 0;
    uint32_t deleted = 0;
    uint32_t exported = 0;
    esp_err_t err = ESP_OK;
    const char *sd_root = NULL;
    FILE *recent_fp = NULL;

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

    sd_root = sdcard_mount_point();
    unlink(FILE_QUEUE_RECENT_TMP);
    recent_fp = fopen(FILE_QUEUE_RECENT_TMP, "wb");
    if (apply_delete_manifest_locked(sd_root, &deleted, &failed) != ESP_OK) {
        err = ESP_FAIL;
    }
    if (rebuild_manifest_from_sd_locked() != ESP_OK) {
        err = ESP_FAIL;
    }
    if (sync_download_manifest_locked(sd_root, &exported, &failed) != ESP_OK) {
        err = ESP_FAIL;
    }
    if (sync_upload_dir_locked(FILE_QUEUE_ROOT_DIR, "", sd_root, recent_fp, &copied, &failed) != ESP_OK) {
        err = ESP_FAIL;
    }
    if (recent_fp) {
        if (fclose(recent_fp) != 0) {
            err = ESP_FAIL;
        } else {
            unlink(FILE_QUEUE_RECENT_PATH);
            if (rename(FILE_QUEUE_RECENT_TMP, FILE_QUEUE_RECENT_PATH) != 0) {
                unlink(FILE_QUEUE_RECENT_TMP);
                err = ESP_FAIL;
            }
        }
        recent_fp = NULL;
    } else {
        unlink(FILE_QUEUE_RECENT_PATH);
    }
    if (rebuild_manifest_from_sd_locked() != ESP_OK) {
        err = ESP_FAIL;
    }

    s_queue.status.sync_in_progress = false;
    s_queue.status.failed_count = failed;
    refresh_status_locked();
    queue_unlock();

    if (out_copied) {
        *out_copied = copied + deleted + exported;
    }
    if (out_failed) {
        *out_failed = failed;
    }
    if (err != ESP_OK || failed > 0) {
        return ESP_FAIL;
    }
    return ESP_OK;
}
