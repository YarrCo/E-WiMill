#include "server_client.h"

#include <ctype.h>
#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "cJSON.h"
#include "esp_err.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "cli.h"
#include "config_store.h"
#include "msc.h"
#include "sdcard.h"
#include "setup_mode.h"
#include "web_fs.h"

#define TAG "WiMill"
#define WIMILL_FIRMWARE_VERSION "0.3"
#define SERVER_TASK_STACK 8192
#define SERVER_TASK_PRIO 4
#define SERVER_RESPONSE_BUF_SIZE 1024
#define SERVER_MESSAGE_LEN 160
#define SERVER_JOB_TYPE_LEN 24
#define SERVER_FILE_NAME_LEN 96
#define SERVER_URL_BUF_LEN 512
#define SERVER_PATH_BUF_LEN 320
#define SERVER_SCAN_PATH_LEN 384
#define SERVER_DOWNLOAD_BUF_SIZE (8 * 1024)
#define SERVER_LOOP_DELAY_MS 1000
#define SERVER_FILE_SYNC_EVERY_POLLS 12
#define SERVER_RETRY_MIN_MS 5000
#define SERVER_RETRY_MAX_MS 30000

typedef struct {
    bool active;
    char type[SERVER_JOB_TYPE_LEN];
    char file_name[SERVER_FILE_NAME_LEN];
} server_job_t;

typedef struct {
    bool active;
    char action[SERVER_JOB_TYPE_LEN];
    char status[8];
    char message[SERVER_MESSAGE_LEN];
} server_result_t;

static TaskHandle_t s_server_task = NULL;
static bool s_hello_ok = false;
static bool s_cached_files_valid = false;
static bool s_files_sync_due = false;
static bool s_pending_auto_attach = false;
static uint64_t s_last_free_space = 0;
static uint64_t s_last_total_space = 0;
static int s_poll_counter = 0;
static server_job_t s_pending_job = {0};
static server_result_t s_pending_result = {0};
static char *s_cached_files_json = NULL;
static uint32_t s_retry_delay_ms = SERVER_RETRY_MIN_MS;

typedef struct {
    char *buf;
    size_t cap;
    size_t len;
    bool truncated;
} http_response_accumulator_t;

static void copy_str(char *dst, size_t dst_len, const char *src)
{
    if (!dst || dst_len == 0) {
        return;
    }
    if (!src) {
        dst[0] = '\0';
        return;
    }
    strncpy(dst, src, dst_len);
    dst[dst_len - 1] = '\0';
}

static void normalize_runtime_config(wimill_config_t *cfg)
{
    if (!cfg) {
        return;
    }
    if (cfg->server_url[0] == '\0') {
        copy_str(cfg->server_url, sizeof(cfg->server_url), CONFIG_SERVER_URL_DEFAULT);
    }
    if (cfg->poll_interval_sec <= 0) {
        cfg->poll_interval_sec = CONFIG_POLL_INTERVAL_DEFAULT;
    }
}

static bool server_client_enabled(const wimill_config_t *cfg)
{
    return cfg && cfg->server_enabled != 0;
}

static bool has_valid_sta_ip(void)
{
    char ip[16] = {0};

    if (setup_mode_get_sta_ip(ip, sizeof(ip)) != ESP_OK) {
        return false;
    }
    return strcmp(ip, "0.0.0.0") != 0 && ip[0] != '\0';
}

static void reset_retry_delay(void)
{
    s_retry_delay_ms = SERVER_RETRY_MIN_MS;
}

static uint32_t next_retry_delay_ms(void)
{
    uint32_t current = s_retry_delay_ms;

    if (s_retry_delay_ms < SERVER_RETRY_MAX_MS) {
        s_retry_delay_ms *= 2;
        if (s_retry_delay_ms > SERVER_RETRY_MAX_MS) {
            s_retry_delay_ms = SERVER_RETRY_MAX_MS;
        }
    }
    return current;
}

static const char *usb_status_str(void)
{
    switch (msc_get_state()) {
    case MSC_STATE_USB_ATTACHED:
        return "attached";
    case MSC_STATE_USB_DETACHED:
        return "detached";
    case MSC_STATE_ERROR:
    default:
        return "unknown";
    }
}

static bool server_busy(void)
{
    return s_pending_job.active || s_pending_result.active || s_pending_auto_attach || cli_is_busy() || web_fs_is_busy();
}

static const char *busy_status_str(void)
{
    return server_busy() ? "busy" : "idle";
}

static void refresh_space_cache(void)
{
    if (!sdcard_is_mounted()) {
        return;
    }

    sd_space_info_t space = {0};
    if (sdcard_get_space(&space) == ESP_OK) {
        s_last_free_space = space.free_bytes;
        s_last_total_space = space.total_bytes;
    }
}

static void build_base_url(char *out, size_t out_len, const char *server_url, const char *path)
{
    size_t len = 0;

    if (!out || out_len == 0) {
        return;
    }

    out[0] = '\0';
    if (!server_url || !path) {
        return;
    }

    len = strlen(server_url);
    if (len > 0 && server_url[len - 1] == '/') {
        snprintf(out, out_len, "%s%s", server_url, path[0] == '/' ? path + 1 : path);
        return;
    }

    snprintf(out, out_len, "%s%s%s", server_url, path[0] == '/' ? "" : "/", path);
}

static esp_err_t build_download_url_path(char *out, size_t out_len, const char *encoded_name)
{
    static const char prefix[] = "/files/server/download/";
    size_t prefix_len = sizeof(prefix) - 1;
    size_t name_len = 0;

    if (!out || out_len == 0 || !encoded_name) {
        return ESP_ERR_INVALID_ARG;
    }

    name_len = strlen(encoded_name);
    if ((prefix_len + name_len + 1) > out_len) {
        return ESP_ERR_INVALID_SIZE;
    }

    memcpy(out, prefix, prefix_len);
    memcpy(out + prefix_len, encoded_name, name_len);
    out[prefix_len + name_len] = '\0';
    return ESP_OK;
}

static esp_err_t build_sd_file_path(char *out, size_t out_len, const char *mount_point, const char *file_name)
{
    size_t mount_len = 0;
    size_t file_len = 0;

    if (!out || out_len == 0 || !mount_point || !file_name) {
        return ESP_ERR_INVALID_ARG;
    }

    mount_len = strlen(mount_point);
    file_len = strlen(file_name);
    if ((mount_len + 1 + file_len + 1) > out_len) {
        return ESP_ERR_INVALID_SIZE;
    }

    memcpy(out, mount_point, mount_len);
    out[mount_len] = '/';
    memcpy(out + mount_len + 1, file_name, file_len);
    out[mount_len + 1 + file_len] = '\0';
    return ESP_OK;
}

static esp_err_t append_suffix(char *out, size_t out_len, const char *base, const char *suffix)
{
    size_t base_len = 0;
    size_t suffix_len = 0;

    if (!out || out_len == 0 || !base || !suffix) {
        return ESP_ERR_INVALID_ARG;
    }

    base_len = strlen(base);
    suffix_len = strlen(suffix);
    if ((base_len + suffix_len + 1) > out_len) {
        return ESP_ERR_INVALID_SIZE;
    }

    memcpy(out, base, base_len);
    memcpy(out + base_len, suffix, suffix_len);
    out[base_len + suffix_len] = '\0';
    return ESP_OK;
}

static bool safe_file_name(const char *name)
{
    if (!name || name[0] == '\0') {
        return false;
    }
    if (strcmp(name, ".") == 0 || strcmp(name, "..") == 0) {
        return false;
    }
    for (size_t i = 0; name[i] != '\0'; ++i) {
        unsigned char ch = (unsigned char)name[i];
        if (ch < 32 || ch == '/' || ch == '\\') {
            return false;
        }
    }
    return true;
}

static void url_encode_segment(const char *src, char *out, size_t out_len)
{
    static const char hex[] = "0123456789ABCDEF";
    size_t di = 0;

    if (!out || out_len == 0) {
        return;
    }

    if (!src) {
        out[0] = '\0';
        return;
    }

    for (size_t si = 0; src[si] != '\0' && di + 1 < out_len; ++si) {
        unsigned char ch = (unsigned char)src[si];
        if (isalnum(ch) || ch == '-' || ch == '_' || ch == '.' || ch == '~') {
            out[di++] = (char)ch;
            continue;
        }
        if (di + 3 >= out_len) {
            break;
        }
        out[di++] = '%';
        out[di++] = hex[(ch >> 4) & 0x0F];
        out[di++] = hex[ch & 0x0F];
    }
    out[di] = '\0';
}

static void format_iso_time(time_t value, char *out, size_t out_len)
{
    struct tm tm_value;

    if (!out || out_len == 0) {
        return;
    }

    memset(&tm_value, 0, sizeof(tm_value));
#if defined(_WIN32)
    gmtime_s(&tm_value, &value);
#else
    gmtime_r(&value, &tm_value);
#endif
    strftime(out, out_len, "%Y-%m-%dT%H:%M:%SZ", &tm_value);
}

static void clear_cached_files(void)
{
    if (s_cached_files_json) {
        cJSON_free(s_cached_files_json);
        s_cached_files_json = NULL;
    }
    s_cached_files_valid = false;
}

static esp_err_t http_collect_response_cb(esp_http_client_event_t *evt)
{
    http_response_accumulator_t *acc = NULL;
    size_t copy_len = 0;

    if (!evt || !evt->user_data) {
        return ESP_OK;
    }

    acc = (http_response_accumulator_t *)evt->user_data;
    if (evt->event_id != HTTP_EVENT_ON_DATA || !evt->data || evt->data_len <= 0 || !acc->buf || acc->cap == 0) {
        return ESP_OK;
    }

    if (acc->len >= (acc->cap - 1)) {
        acc->truncated = true;
        return ESP_OK;
    }

    copy_len = (size_t)evt->data_len;
    if (copy_len > ((acc->cap - 1) - acc->len)) {
        copy_len = (acc->cap - 1) - acc->len;
        acc->truncated = true;
    }

    memcpy(acc->buf + acc->len, evt->data, copy_len);
    acc->len += copy_len;
    acc->buf[acc->len] = '\0';
    return ESP_OK;
}

static esp_err_t http_post_json(const char *url, cJSON *payload, char *response, size_t response_len, int *status_code)
{
    http_response_accumulator_t response_acc = {0};
    esp_http_client_config_t config = {
        .url = url,
        .timeout_ms = 2500,
        .buffer_size = 1024,
        .buffer_size_tx = 1024,
        .event_handler = http_collect_response_cb,
        .user_data = &response_acc,
    };
    esp_http_client_handle_t client = NULL;
    char *body = NULL;
    esp_err_t err = ESP_FAIL;

    if (!url || !payload) {
        return ESP_ERR_INVALID_ARG;
    }

    if (response && response_len > 0) {
        response[0] = '\0';
        response_acc.buf = response;
        response_acc.cap = response_len;
    }
    if (status_code) {
        *status_code = 0;
    }

    body = cJSON_PrintUnformatted(payload);
    if (!body) {
        return ESP_ERR_NO_MEM;
    }

    client = esp_http_client_init(&config);
    if (!client) {
        cJSON_free(body);
        return ESP_FAIL;
    }

    esp_http_client_set_method(client, HTTP_METHOD_POST);
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "Accept", "application/json");
    esp_http_client_set_post_field(client, body, (int)strlen(body));

    err = esp_http_client_perform(client);
    if (err == ESP_OK) {
        if (status_code) {
            *status_code = esp_http_client_get_status_code(client);
        }
        if (response_acc.truncated) {
            ESP_LOGW(TAG, "HTTP response truncated for %s", url);
        }
    }

    esp_http_client_cleanup(client);
    cJSON_free(body);
    return err;
}

static esp_err_t download_to_sd(const wimill_config_t *cfg, const char *file_name)
{
    esp_http_client_config_t config = {
        .timeout_ms = 5000,
        .buffer_size = 1024,
        .buffer_size_tx = 1024,
    };
    esp_http_client_handle_t client = NULL;
    uint8_t *buf = NULL;
    FILE *fp = NULL;
    char encoded_name[SERVER_PATH_BUF_LEN];
    char url[SERVER_URL_BUF_LEN];
    char url_path[SERVER_PATH_BUF_LEN];
    char full_path[SERVER_SCAN_PATH_LEN];
    char tmp_path[SERVER_SCAN_PATH_LEN];
    char bak_path[SERVER_SCAN_PATH_LEN];
    struct stat st;
    esp_err_t err = ESP_FAIL;
    bool target_exists = false;
    bool backup_made = false;

    if (!cfg || !file_name || !safe_file_name(file_name)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (msc_get_state() != MSC_STATE_USB_DETACHED || !sdcard_is_mounted()) {
        return ESP_ERR_INVALID_STATE;
    }

    url_encode_segment(file_name, encoded_name, sizeof(encoded_name));
    if (build_download_url_path(url_path, sizeof(url_path), encoded_name) != ESP_OK) {
        return ESP_ERR_INVALID_SIZE;
    }
    build_base_url(url, sizeof(url), cfg->server_url, url_path);

    if (build_sd_file_path(full_path, sizeof(full_path), sdcard_mount_point(), file_name) != ESP_OK) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (append_suffix(tmp_path, sizeof(tmp_path), full_path, ".part") != ESP_OK) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (append_suffix(bak_path, sizeof(bak_path), full_path, ".bak") != ESP_OK) {
        return ESP_ERR_INVALID_SIZE;
    }

    unlink(tmp_path);
    unlink(bak_path);
    if (stat(full_path, &st) == 0) {
        if (S_ISDIR(st.st_mode)) {
            return ESP_ERR_INVALID_STATE;
        }
        target_exists = true;
    }

    fp = fopen(tmp_path, "wb");
    if (!fp) {
        return ESP_FAIL;
    }

    buf = malloc(SERVER_DOWNLOAD_BUF_SIZE);
    if (!buf) {
        fclose(fp);
        unlink(tmp_path);
        return ESP_ERR_NO_MEM;
    }

    config.url = url;
    client = esp_http_client_init(&config);
    if (!client) {
        free(buf);
        fclose(fp);
        unlink(tmp_path);
        return ESP_FAIL;
    }

    esp_http_client_set_method(client, HTTP_METHOD_GET);
    err = esp_http_client_open(client, 0);
    if (err != ESP_OK) {
        goto cleanup;
    }

    if (esp_http_client_fetch_headers(client) < 0) {
        err = ESP_FAIL;
        goto cleanup;
    }
    if (esp_http_client_get_status_code(client) != 200) {
        err = ESP_FAIL;
        goto cleanup;
    }

    while (true) {
        int read_len = esp_http_client_read(client, (char *)buf, SERVER_DOWNLOAD_BUF_SIZE);
        if (read_len < 0) {
            err = ESP_FAIL;
            goto cleanup;
        }
        if (read_len == 0) {
            err = ESP_OK;
            break;
        }
        if (fwrite(buf, 1, (size_t)read_len, fp) != (size_t)read_len) {
            err = ESP_FAIL;
            goto cleanup;
        }
    }

cleanup:
    if (fp) {
        fflush(fp);
        fsync(fileno(fp));
        fclose(fp);
    }
    if (client) {
        esp_http_client_close(client);
        esp_http_client_cleanup(client);
    }
    if (buf) {
        free(buf);
    }
    if (err == ESP_OK) {
        if (target_exists) {
            if (rename(full_path, bak_path) != 0) {
                unlink(tmp_path);
                return ESP_FAIL;
            }
            backup_made = true;
        }
        if (rename(tmp_path, full_path) != 0) {
            if (backup_made) {
                rename(bak_path, full_path);
            }
            unlink(tmp_path);
            return ESP_FAIL;
        }
        if (backup_made) {
            unlink(bak_path);
        }
        refresh_space_cache();
        return ESP_OK;
    }
    unlink(tmp_path);
    return err;
}

static bool append_file_entry(cJSON *array, const char *display_name, const struct stat *st)
{
    cJSON *item = NULL;
    char modified_at[32];

    if (!array || !display_name || !st) {
        return false;
    }

    item = cJSON_CreateObject();
    if (!item) {
        return false;
    }

    format_iso_time(st->st_mtime, modified_at, sizeof(modified_at));
    if (!cJSON_AddStringToObject(item, "file_name", display_name) ||
        !cJSON_AddStringToObject(item, "modified_at", modified_at) ||
        !cJSON_AddBoolToObject(item, "is_dir", S_ISDIR(st->st_mode))) {
        cJSON_Delete(item);
        return false;
    }

    if (S_ISDIR(st->st_mode)) {
        if (!cJSON_AddNullToObject(item, "file_size")) {
            cJSON_Delete(item);
            return false;
        }
    } else if (!cJSON_AddNumberToObject(item, "file_size", (double)st->st_size)) {
        cJSON_Delete(item);
        return false;
    }

    cJSON_AddItemToArray(array, item);
    return true;
}

static esp_err_t collect_files_recursive(cJSON *array, const char *fs_path, const char *rel_path)
{
    DIR *dir = NULL;
    struct dirent *entry = NULL;

    if (!array || !fs_path || !rel_path) {
        return ESP_ERR_INVALID_ARG;
    }

    dir = opendir(fs_path);
    if (!dir) {
        return ESP_FAIL;
    }

    while ((entry = readdir(dir)) != NULL) {
        char child_fs[SERVER_SCAN_PATH_LEN];
        char child_rel[SERVER_SCAN_PATH_LEN];
        struct stat st;

        if (strcmp(entry->d_name, ".") == 0 || strcmp(entry->d_name, "..") == 0) {
            continue;
        }

        snprintf(child_fs, sizeof(child_fs), "%s/%s", fs_path, entry->d_name);
        if (rel_path[0] == '\0') {
            snprintf(child_rel, sizeof(child_rel), "%s", entry->d_name);
        } else {
            snprintf(child_rel, sizeof(child_rel), "%s/%s", rel_path, entry->d_name);
        }

        if (stat(child_fs, &st) != 0) {
            continue;
        }
        if (!append_file_entry(array, child_rel, &st)) {
            closedir(dir);
            return ESP_ERR_NO_MEM;
        }
        if (S_ISDIR(st.st_mode)) {
            esp_err_t err = collect_files_recursive(array, child_fs, child_rel);
            if (err != ESP_OK) {
                closedir(dir);
                return err;
            }
        }
    }

    closedir(dir);
    return ESP_OK;
}

static esp_err_t capture_files_snapshot(void)
{
    cJSON *array = NULL;
    char *json = NULL;
    esp_err_t err = ESP_OK;

    if (msc_get_state() != MSC_STATE_USB_DETACHED || !sdcard_is_mounted()) {
        return ESP_ERR_INVALID_STATE;
    }

    refresh_space_cache();
    array = cJSON_CreateArray();
    if (!array) {
        return ESP_ERR_NO_MEM;
    }

    err = collect_files_recursive(array, sdcard_mount_point(), "");
    if (err != ESP_OK) {
        cJSON_Delete(array);
        return err;
    }

    json = cJSON_PrintUnformatted(array);
    cJSON_Delete(array);
    if (!json) {
        return ESP_ERR_NO_MEM;
    }

    clear_cached_files();
    s_cached_files_json = json;
    s_cached_files_valid = true;
    return ESP_OK;
}

static cJSON *build_files_payload(const wimill_config_t *cfg)
{
    cJSON *root = NULL;
    cJSON *files = NULL;

    if (!cfg) {
        return NULL;
    }

    if (!s_cached_files_valid) {
        return NULL;
    }

    files = cJSON_Parse(s_cached_files_json);
    if (!files || !cJSON_IsArray(files)) {
        if (files) {
            cJSON_Delete(files);
        }
        return NULL;
    }

    root = cJSON_CreateObject();
    if (!root) {
        cJSON_Delete(files);
        return NULL;
    }

    if (!cJSON_AddStringToObject(root, "device_name", cfg->dev_name)) {
        cJSON_Delete(files);
        cJSON_Delete(root);
        return NULL;
    }
    cJSON_AddItemToObject(root, "files", files);
    return root;
}

static esp_err_t send_files_snapshot(const wimill_config_t *cfg, bool refresh_now)
{
    char url[SERVER_URL_BUF_LEN];
    char response[SERVER_RESPONSE_BUF_SIZE];
    cJSON *payload = NULL;
    int status_code = 0;
    esp_err_t err = ESP_FAIL;

    if (!cfg) {
        return ESP_ERR_INVALID_ARG;
    }

    if (refresh_now) {
        err = capture_files_snapshot();
        if (err != ESP_OK) {
            return err;
        }
    } else if (!s_cached_files_valid && msc_get_state() == MSC_STATE_USB_DETACHED && sdcard_is_mounted()) {
        err = capture_files_snapshot();
        if (err != ESP_OK) {
            return err;
        }
    }

    if (!s_cached_files_valid) {
        ESP_LOGI(TAG, "FILES sync deferred: no cached snapshot yet");
        return ESP_ERR_INVALID_STATE;
    }

    payload = build_files_payload(cfg);
    if (!payload) {
        return ESP_ERR_NO_MEM;
    }

    build_base_url(url, sizeof(url), cfg->server_url, "/device/files");
    err = http_post_json(url, payload, response, sizeof(response), &status_code);
    cJSON_Delete(payload);

    if (err != ESP_OK || status_code < 200 || status_code >= 300) {
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "FILES sync OK");
    s_files_sync_due = false;
    return ESP_OK;
}

static cJSON *build_hello_payload(const wimill_config_t *cfg)
{
    cJSON *root = NULL;
    char ip[16] = {0};

    if (!cfg) {
        return NULL;
    }

    setup_mode_get_sta_ip(ip, sizeof(ip));
    refresh_space_cache();

    root = cJSON_CreateObject();
    if (!root) {
        return NULL;
    }
    cJSON_AddStringToObject(root, "device_name", cfg->dev_name);
    cJSON_AddStringToObject(root, "firmware_version", WIMILL_FIRMWARE_VERSION);
    cJSON_AddStringToObject(root, "ip_address", ip);
    cJSON_AddNumberToObject(root, "free_space", (double)s_last_free_space);
    cJSON_AddNumberToObject(root, "total_space", (double)s_last_total_space);
    return root;
}

static cJSON *build_poll_payload(const wimill_config_t *cfg)
{
    cJSON *root = NULL;
    char ip[16] = {0};

    if (!cfg) {
        return NULL;
    }

    setup_mode_get_sta_ip(ip, sizeof(ip));
    refresh_space_cache();

    root = cJSON_CreateObject();
    if (!root) {
        return NULL;
    }
    cJSON_AddStringToObject(root, "device_name", cfg->dev_name);
    cJSON_AddStringToObject(root, "firmware_version", WIMILL_FIRMWARE_VERSION);
    cJSON_AddStringToObject(root, "connection_status", "online");
    cJSON_AddStringToObject(root, "usb_status", usb_status_str());
    cJSON_AddStringToObject(root, "busy_status", busy_status_str());
    cJSON_AddNumberToObject(root, "free_space", (double)s_last_free_space);
    cJSON_AddNumberToObject(root, "total_space", (double)s_last_total_space);
    cJSON_AddStringToObject(root, "ip_address", ip);
    return root;
}

static bool parse_authorized_response(const char *response, char *reason, size_t reason_len)
{
    cJSON *root = NULL;
    cJSON *authorized = NULL;
    cJSON *reason_item = NULL;
    bool ok = false;

    if (reason && reason_len > 0) {
        reason[0] = '\0';
    }
    if (!response || response[0] == '\0') {
        return false;
    }

    root = cJSON_Parse(response);
    if (!root) {
        return false;
    }

    authorized = cJSON_GetObjectItemCaseSensitive(root, "authorized");
    ok = cJSON_IsBool(authorized) && cJSON_IsTrue(authorized);
    if (!ok && reason && reason_len > 0) {
        reason_item = cJSON_GetObjectItemCaseSensitive(root, "reason");
        if (cJSON_IsString(reason_item) && reason_item->valuestring) {
            copy_str(reason, reason_len, reason_item->valuestring);
        }
    }
    cJSON_Delete(root);
    return ok;
}

static bool send_hello(const wimill_config_t *cfg)
{
    char url[SERVER_URL_BUF_LEN];
    char response[SERVER_RESPONSE_BUF_SIZE];
    char reason[64];
    cJSON *payload = NULL;
    int status_code = 0;
    esp_err_t err = ESP_FAIL;

    payload = build_hello_payload(cfg);
    if (!payload) {
        return false;
    }

    build_base_url(url, sizeof(url), cfg->server_url, "/device/hello");
    err = http_post_json(url, payload, response, sizeof(response), &status_code);
    cJSON_Delete(payload);

    if (err != ESP_OK || status_code < 200 || status_code >= 300) {
        ESP_LOGW(TAG, "HELLO failed: err=%s status=%d", esp_err_to_name(err), status_code);
        return false;
    }
    if (!parse_authorized_response(response, reason, sizeof(reason))) {
        ESP_LOGW(TAG, "HELLO rejected: %s", reason[0] ? reason : "unknown");
        return false;
    }

    ESP_LOGI(TAG, "HELLO OK");
    s_hello_ok = true;
    s_files_sync_due = true;
    return true;
}

static void set_pending_job(const char *type, const char *file_name)
{
    s_pending_job.active = true;
    copy_str(s_pending_job.type, sizeof(s_pending_job.type), type);
    copy_str(s_pending_job.file_name, sizeof(s_pending_job.file_name), file_name);
}

static void clear_pending_job(void)
{
    memset(&s_pending_job, 0, sizeof(s_pending_job));
}

static void queue_action_result(const char *action, const char *status, const char *message)
{
    s_pending_result.active = true;
    copy_str(s_pending_result.action, sizeof(s_pending_result.action), action);
    copy_str(s_pending_result.status, sizeof(s_pending_result.status), status);
    copy_str(s_pending_result.message, sizeof(s_pending_result.message), message);
}

static esp_err_t send_action_result(const wimill_config_t *cfg)
{
    char url[SERVER_URL_BUF_LEN];
    char response[SERVER_RESPONSE_BUF_SIZE];
    cJSON *payload = NULL;
    int status_code = 0;
    esp_err_t err = ESP_FAIL;

    if (!cfg || !s_pending_result.active) {
        return ESP_ERR_INVALID_STATE;
    }

    payload = cJSON_CreateObject();
    if (!payload) {
        return ESP_ERR_NO_MEM;
    }

    cJSON_AddStringToObject(payload, "device_name", cfg->dev_name);
    cJSON_AddStringToObject(payload, "action", s_pending_result.action);
    cJSON_AddStringToObject(payload, "status", s_pending_result.status);
    cJSON_AddStringToObject(payload, "message", s_pending_result.message);

    build_base_url(url, sizeof(url), cfg->server_url, "/device/action-result");
    err = http_post_json(url, payload, response, sizeof(response), &status_code);
    cJSON_Delete(payload);

    if (err != ESP_OK || status_code < 200 || status_code >= 300) {
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "ACTION RESULT OK: %s %s", s_pending_result.action, s_pending_result.status);
    memset(&s_pending_result, 0, sizeof(s_pending_result));
    return ESP_OK;
}

static esp_err_t poll_server(const wimill_config_t *cfg)
{
    char url[SERVER_URL_BUF_LEN];
    char response[SERVER_RESPONSE_BUF_SIZE];
    cJSON *payload = NULL;
    cJSON *root = NULL;
    cJSON *job = NULL;
    cJSON *file_name = NULL;
    cJSON *authorized = NULL;
    cJSON *reason = NULL;
    int status_code = 0;
    esp_err_t err = ESP_FAIL;

    payload = build_poll_payload(cfg);
    if (!payload) {
        return ESP_ERR_NO_MEM;
    }

    build_base_url(url, sizeof(url), cfg->server_url, "/device/poll");
    ESP_LOGI(TAG, "POLL...");
    err = http_post_json(url, payload, response, sizeof(response), &status_code);
    cJSON_Delete(payload);
    if (err != ESP_OK || status_code < 200 || status_code >= 300) {
        return ESP_FAIL;
    }

    root = cJSON_Parse(response);
    if (!root) {
        return ESP_FAIL;
    }

    authorized = cJSON_GetObjectItemCaseSensitive(root, "authorized");
    if (cJSON_IsBool(authorized) && !cJSON_IsTrue(authorized)) {
        reason = cJSON_GetObjectItemCaseSensitive(root, "reason");
        ESP_LOGW(TAG, "POLL rejected: %s", cJSON_IsString(reason) ? reason->valuestring : "unknown");
        s_hello_ok = false;
        cJSON_Delete(root);
        return ESP_FAIL;
    }

    job = cJSON_GetObjectItemCaseSensitive(root, "job");
    file_name = cJSON_GetObjectItemCaseSensitive(root, "file_name");
    if (cJSON_IsString(job) && strcmp(job->valuestring, "none") != 0) {
        if (!s_pending_job.active && !s_pending_result.active) {
            set_pending_job(job->valuestring, cJSON_IsString(file_name) ? file_name->valuestring : "");
        }
    }
    cJSON_Delete(root);
    s_poll_counter++;
    if ((s_poll_counter % SERVER_FILE_SYNC_EVERY_POLLS) == 0) {
        s_files_sync_due = true;
    }
    return ESP_OK;
}

static bool safe_to_switch_usb(void)
{
    return !cli_is_busy() && !web_fs_is_busy();
}

static bool safe_to_use_sd(void)
{
    return msc_get_state() == MSC_STATE_USB_DETACHED && sdcard_is_mounted() && safe_to_switch_usb();
}

static void try_auto_attach(void)
{
    if (!s_pending_auto_attach) {
        return;
    }
    if (msc_get_state() == MSC_STATE_USB_ATTACHED) {
        s_pending_auto_attach = false;
        return;
    }
    if (!safe_to_switch_usb()) {
        return;
    }

    if (msc_attach() == ESP_OK) {
        s_pending_auto_attach = false;
        s_files_sync_due = true;
        ESP_LOGI(TAG, "AUTO ATTACH OK");
    }
}

static void finish_job_with_error(const char *message)
{
    queue_action_result(s_pending_job.type, "error", message);
    clear_pending_job();
}

static void finish_job_done(const char *message)
{
    queue_action_result(s_pending_job.type, "done", message);
    clear_pending_job();
}

esp_err_t server_client_prepare_boot_snapshot(void)
{
    esp_err_t err = ESP_OK;
    wimill_config_t cfg;

    if (config_load(&cfg) != ESP_OK) {
        config_load_defaults(&cfg);
    }
    normalize_runtime_config(&cfg);
    if (!server_client_enabled(&cfg)) {
        ESP_LOGI(TAG, "Server client disabled; skipping boot snapshot");
        return ESP_OK;
    }

    if (sdcard_is_mounted()) {
        return ESP_OK;
    }

    sdcard_set_mode(SDCARD_MODE_APP);

    err = sdcard_mount();
    if (err != ESP_OK) {
        sdcard_set_mode(SDCARD_MODE_USB);
        return err;
    }

    err = capture_files_snapshot();
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "BOOT snapshot captured");
    }

    if (sdcard_unmount() != ESP_OK) {
        ESP_LOGW(TAG, "BOOT snapshot unmount failed");
    }

    sdcard_set_mode(SDCARD_MODE_USB);
    return err;
}

static void process_download_job(const wimill_config_t *cfg)
{
    esp_err_t err = ESP_OK;

    ESP_LOGI(TAG, "JOB: download_file");
    if (!safe_file_name(s_pending_job.file_name)) {
        finish_job_with_error("bad_file_name");
        return;
    }
    if (msc_get_state() != MSC_STATE_USB_DETACHED || !sdcard_is_mounted()) {
        ESP_LOGI(TAG, "download_file deferred: usb_status=%s", usb_status_str());
        if (msc_get_state() == MSC_STATE_USB_ATTACHED && safe_to_switch_usb()) {
            if (msc_detach() == ESP_OK) {
                ESP_LOGI(TAG, "download_file FSM: detached, waiting next loop");
            }
        }
        return;
    }
    if (!safe_to_use_sd()) {
        return;
    }

    err = download_to_sd(cfg, s_pending_job.file_name);
    if (err != ESP_OK) {
        finish_job_with_error("download_failed");
        return;
    }
    if (capture_files_snapshot() != ESP_OK) {
        finish_job_with_error("files_snapshot_failed");
        return;
    }
    s_files_sync_due = true;
    s_pending_auto_attach = true;
    ESP_LOGI(TAG, "DOWNLOAD OK");
    finish_job_done("download_ok");
}

static void process_attach_job(void)
{
    ESP_LOGI(TAG, "JOB: attach");
    if (msc_get_state() == MSC_STATE_USB_ATTACHED) {
        finish_job_done("already_attached");
        return;
    }
    if (!safe_to_switch_usb()) {
        return;
    }
    if (safe_to_use_sd() && capture_files_snapshot() == ESP_OK) {
        s_files_sync_due = true;
    }
    if (msc_attach() != ESP_OK) {
        finish_job_with_error("attach_failed");
        return;
    }
    finish_job_done("attach_ok");
}

static void process_detach_job(void)
{
    ESP_LOGI(TAG, "JOB: detach");
    if (msc_get_state() == MSC_STATE_USB_DETACHED) {
        finish_job_done("already_detached");
        return;
    }
    if (!safe_to_switch_usb()) {
        return;
    }
    if (msc_detach() != ESP_OK) {
        finish_job_with_error("detach_failed");
        return;
    }
    if (capture_files_snapshot() == ESP_OK) {
        s_files_sync_due = true;
    }
    finish_job_done("detach_ok");
}

static void process_refresh_files_job(const wimill_config_t *cfg)
{
    ESP_LOGI(TAG, "JOB: refresh_files");
    if (msc_get_state() == MSC_STATE_USB_DETACHED && sdcard_is_mounted()) {
        if (!safe_to_use_sd()) {
            return;
        }
        if (send_files_snapshot(cfg, true) != ESP_OK) {
            finish_job_with_error("files_sync_failed");
            return;
        }
        finish_job_done("files_synced");
        return;
    }

    ESP_LOGI(TAG, "refresh_files using cached snapshot: usb_status=%s", usb_status_str());
    if (send_files_snapshot(cfg, false) != ESP_OK) {
        finish_job_with_error("files_sync_failed");
        return;
    }
    finish_job_done("files_synced");
}

static void process_pending_job(const wimill_config_t *cfg)
{
    if (!s_pending_job.active || !cfg) {
        return;
    }

    if (strcmp(s_pending_job.type, "download_file") == 0) {
        process_download_job(cfg);
        return;
    }
    if (strcmp(s_pending_job.type, "attach") == 0) {
        process_attach_job();
        return;
    }
    if (strcmp(s_pending_job.type, "detach") == 0) {
        process_detach_job();
        return;
    }
    if (strcmp(s_pending_job.type, "refresh_files") == 0) {
        process_refresh_files_job(cfg);
        return;
    }

    finish_job_with_error("unsupported_job");
}

static void server_client_task(void *arg)
{
    bool was_connected = false;
    TickType_t last_poll_tick = 0;
    TickType_t next_retry_tick = 0;

    (void)arg;

    for (;;) {
        wimill_config_t cfg;
        bool connected = setup_mode_is_sta_connected();
        TickType_t now = xTaskGetTickCount();

        if (!connected || !has_valid_sta_ip()) {
            if (was_connected) {
                s_hello_ok = false;
                last_poll_tick = 0;
                next_retry_tick = 0;
                reset_retry_delay();
            }
            was_connected = false;
            vTaskDelay(pdMS_TO_TICKS(SERVER_LOOP_DELAY_MS));
            continue;
        }
        was_connected = true;

        if (next_retry_tick != 0 && now < next_retry_tick) {
            vTaskDelay(pdMS_TO_TICKS(SERVER_LOOP_DELAY_MS));
            continue;
        }

        if (config_load(&cfg) != ESP_OK) {
            config_load_defaults(&cfg);
        }
        normalize_runtime_config(&cfg);

        if (!s_hello_ok) {
            if (send_hello(&cfg)) {
                reset_retry_delay();
                next_retry_tick = 0;
            } else {
                next_retry_tick = now + pdMS_TO_TICKS(next_retry_delay_ms());
            }
            vTaskDelay(pdMS_TO_TICKS(SERVER_LOOP_DELAY_MS));
            continue;
        }

        if (s_pending_result.active) {
            if (send_action_result(&cfg) == ESP_OK) {
                reset_retry_delay();
                next_retry_tick = 0;
            } else {
                next_retry_tick = now + pdMS_TO_TICKS(next_retry_delay_ms());
                vTaskDelay(pdMS_TO_TICKS(SERVER_LOOP_DELAY_MS));
                continue;
            }
        }

        if (!s_pending_result.active) {
            try_auto_attach();
        }

        if (s_files_sync_due && !s_pending_result.active) {
            bool need_fresh = (msc_get_state() == MSC_STATE_USB_DETACHED && sdcard_is_mounted());
            esp_err_t files_err = send_files_snapshot(&cfg, need_fresh);
            if (files_err == ESP_OK) {
                reset_retry_delay();
                next_retry_tick = 0;
            } else if (files_err == ESP_ERR_INVALID_STATE) {
                next_retry_tick = 0;
            } else {
                next_retry_tick = now + pdMS_TO_TICKS(next_retry_delay_ms());
                vTaskDelay(pdMS_TO_TICKS(SERVER_LOOP_DELAY_MS));
                continue;
            }
        }

        if (!s_pending_result.active) {
            process_pending_job(&cfg);
        }

        if ((last_poll_tick == 0) ||
            ((now - last_poll_tick) >= pdMS_TO_TICKS(cfg.poll_interval_sec * 1000))) {
            if (poll_server(&cfg) == ESP_OK) {
                last_poll_tick = now;
                reset_retry_delay();
                next_retry_tick = 0;
            } else if (!s_hello_ok) {
                last_poll_tick = 0;
                next_retry_tick = now + pdMS_TO_TICKS(next_retry_delay_ms());
            } else {
                last_poll_tick = now;
                next_retry_tick = now + pdMS_TO_TICKS(next_retry_delay_ms());
            }
        }

        vTaskDelay(pdMS_TO_TICKS(SERVER_LOOP_DELAY_MS));
    }
}

esp_err_t server_client_start(void)
{
    wimill_config_t cfg;

    if (s_server_task) {
        return ESP_OK;
    }
    if (config_load(&cfg) != ESP_OK) {
        config_load_defaults(&cfg);
    }
    normalize_runtime_config(&cfg);
    if (!server_client_enabled(&cfg)) {
        ESP_LOGI(TAG, "Server client disabled in config");
        return ESP_OK;
    }

    if (xTaskCreate(server_client_task, "server_client", SERVER_TASK_STACK, NULL,
                    SERVER_TASK_PRIO, &s_server_task) != pdPASS) {
        s_server_task = NULL;
        return ESP_FAIL;
    }
    return ESP_OK;
}
