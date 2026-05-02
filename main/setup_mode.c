#include "setup_mode.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "lwip/inet.h"
#include "mdns.h"

#include "config_store.h"
#include "led_status.h"
#include "msc.h"
#include "sdcard.h"
#include "usb_trace.h"
#include "web_fs.h"

#define TAG "SETUP"
#define AP_PASS "wimill1234"
#define STA_CONNECT_TIMEOUT_MS 30000
#define MDNS_NAME_LIMIT 24

static bool s_active = false;
static bool s_wifi_inited = false;
static bool s_handlers_registered = false;
static bool s_mdns_inited = false;
static bool s_mdns_service_added = false;
static bool s_sta_connecting = false;
static bool s_sta_connected = false;
static bool s_sta_task_running = false;
static bool s_sta_only_mode = false;
static bool s_wifi_scan_running = false;
static bool s_sta_recovery_pending = false;
static bool s_sta_recovery_running = false;
static httpd_handle_t s_http = NULL;
static uint16_t s_http_port = 0;
static esp_netif_t *s_ap_netif = NULL;
static esp_netif_t *s_sta_netif = NULL;
static wifi_config_t s_ap_cfg = {0};
static bool s_ap_cfg_valid = false;
static char s_ap_ssid[32] = {0};
static char s_ap_ip[16] = {0};
static char s_sta_ip[16] = "0.0.0.0";
static char s_sta_error[32] = {0};
static char s_mdns_name[32] = {0};
static int s_sta_rssi = 0;
static esp_timer_handle_t s_sta_timer = NULL;
static esp_timer_handle_t s_apply_timer = NULL;
static esp_timer_handle_t s_reboot_timer = NULL;
static esp_timer_handle_t s_sta_recovery_timer = NULL;
static wimill_config_t s_cfg;
static SemaphoreHandle_t s_cfg_mutex = NULL;
static SemaphoreHandle_t s_state_mutex = NULL;

static esp_err_t setup_http_start(void);
static bool start_sta_connect_async(void);
static void schedule_sta_connect(void);
static void schedule_sta_recovery(void);
static esp_err_t setup_wifi_init_base(void);
static esp_err_t setup_sta_only_start(void);
static esp_err_t http_wifi_profiles_get(httpd_req_t *req);
static esp_err_t http_wifi_profile_save(httpd_req_t *req);
static esp_err_t http_wifi_profile_activate(httpd_req_t *req);
static esp_err_t http_wifi_profile_delete(httpd_req_t *req);
static esp_err_t http_wifi_profile_pin_post(httpd_req_t *req);
static esp_err_t http_wifi_scan_post(httpd_req_t *req);

static esp_err_t register_setup_uri_checked(httpd_handle_t server, const httpd_uri_t *uri)
{
    esp_err_t err = httpd_register_uri_handler(server, uri);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "register uri failed: %s (%s)", uri ? uri->uri : "<null>", esp_err_to_name(err));
    }
    return err;
}

static void reboot_timer_cb(void *arg)
{
    (void)arg;
    esp_restart();
}

static esp_err_t schedule_reboot_ms(uint32_t delay_ms)
{
    if (!s_reboot_timer)
    {
        const esp_timer_create_args_t args = {
            .callback = reboot_timer_cb,
            .name = "setup_reboot",
            .skip_unhandled_events = true,
        };
        esp_err_t err = esp_timer_create(&args, &s_reboot_timer);
        if (err != ESP_OK)
            return err;
    }

    esp_timer_stop(s_reboot_timer);
    return esp_timer_start_once(s_reboot_timer, (uint64_t)delay_ms * 1000ULL);
}

// --- HELPER FUNCTIONS ---

static void cfg_lock(void)
{
    if (s_cfg_mutex)
        xSemaphoreTake(s_cfg_mutex, portMAX_DELAY);
}

static void cfg_unlock(void)
{
    if (s_cfg_mutex)
        xSemaphoreGive(s_cfg_mutex);
}

static void state_lock(void)
{
    if (s_state_mutex)
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
}

static void state_unlock(void)
{
    if (s_state_mutex)
        xSemaphoreGive(s_state_mutex);
}

static void json_sanitize(char *dst, size_t dst_len, const char *src)
{
    size_t di = 0;
    if (!dst || dst_len == 0)
        return;
    if (!src)
    {
        dst[0] = '\0';
        return;
    }
    for (size_t si = 0; src[si] != '\0' && di + 1 < dst_len; ++si)
    {
        unsigned char ch = (unsigned char)src[si];
        if (ch < 32)
            continue;
        if (ch == '"' || ch == '\\')
        {
            dst[di++] = '_';
            continue;
        }
        dst[di++] = (char)ch;
    }
    dst[di] = '\0';
}

static void format_bssid_string(char *dst, size_t dst_len, const uint8_t *bssid)
{
    if (!dst || dst_len == 0)
        return;
    if (!bssid) {
        dst[0] = '\0';
        return;
    }
    snprintf(dst, dst_len, "%02X:%02X:%02X:%02X:%02X:%02X",
             bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5]);
}

static bool parse_bssid_string(const char *src, uint8_t out[6])
{
    unsigned int vals[6];
    if (!src || !out)
        return false;
    if (sscanf(src, "%2x:%2x:%2x:%2x:%2x:%2x",
               &vals[0], &vals[1], &vals[2], &vals[3], &vals[4], &vals[5]) != 6) {
        return false;
    }
    for (int i = 0; i < 6; ++i)
        out[i] = (uint8_t)vals[i];
    return true;
}

static void set_sta_error(const char *msg)
{
    state_lock();
    if (msg)
    {
        strncpy(s_sta_error, msg, sizeof(s_sta_error));
        s_sta_error[sizeof(s_sta_error) - 1] = '\0';
    }
    else
    {
        s_sta_error[0] = '\0';
    }
    state_unlock();
}

static const char *usb_mode_str(void)
{
    msc_state_t st = msc_get_state();
    switch (st)
    {
    case MSC_STATE_USB_ATTACHED:
        return "ATTACHED";
    case MSC_STATE_USB_DETACHED:
        return "DETACHED";
    default:
        return "ERROR";
    }
}

static void sanitize_dev_name(const char *src, char *out, size_t out_len, const uint8_t mac[6])
{
    size_t di = 0;
    bool last_dash = false;
    if (!out || out_len == 0)
        return;
    for (size_t si = 0; src && src[si] != '\0' && di + 1 < out_len && di < MDNS_NAME_LIMIT; ++si)
    {
        char ch = (char)tolower((unsigned char)src[si]);
        if (ch == ' ' || ch == '_')
            ch = '-';
        if (!((ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '-'))
            continue;
        if (ch == '-')
        {
            if (di == 0 || last_dash)
                continue;
            last_dash = true;
        }
        else
        {
            last_dash = false;
        }
        out[di++] = ch;
    }
    if (di > 0 && out[di - 1] == '-')
        di--;
    out[di] = '\0';
    if (di == 0)
        snprintf(out, out_len, "ewimill-%02x%02x", mac[4], mac[5]);
}

static void update_mdns_name(void)
{
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    char name[32];
    cfg_lock();
    sanitize_dev_name(s_cfg.dev_name, name, sizeof(name), mac);
    cfg_unlock();
    state_lock();
    strncpy(s_mdns_name, name, sizeof(s_mdns_name));
    s_mdns_name[sizeof(s_mdns_name) - 1] = '\0';
    state_unlock();
}

static esp_err_t setup_mdns_start(uint16_t port)
{
    esp_err_t err = ESP_OK;
    if (!s_mdns_inited)
    {
        err = mdns_init();
        if (err != ESP_OK)
            return err;
        s_mdns_inited = true;
    }
    state_lock();
    char host[32];
    strncpy(host, s_mdns_name, sizeof(host));
    host[sizeof(host) - 1] = '\0';
    state_unlock();
    err = mdns_hostname_set(host);
    if (err != ESP_OK)
        return err;
    mdns_instance_name_set("E-WiMill");
    if (s_mdns_service_added)
        mdns_service_remove("_http", "_tcp");
    err = mdns_service_add(NULL, "_http", "_tcp", port, NULL, 0);
    if (err == ESP_OK)
        s_mdns_service_added = true;
    return err;
}

// --- WIFI LOGIC ---

static void sta_connect_timeout_cb(void *arg)
{
    (void)arg;
    state_lock();
    bool connected = s_sta_connected;
    state_unlock();
    if (connected)
        return;
    set_sta_error("timeout");
    state_lock();
    s_sta_connecting = false;
    state_unlock();
    esp_wifi_disconnect();
    if (s_sta_only_mode)
    {
        led_status_set_wifi(false);
        schedule_sta_recovery();
        return;
    }
    if (s_ap_cfg_valid)
    {
        esp_wifi_set_mode(WIFI_MODE_AP);
        esp_wifi_set_config(WIFI_IF_AP, &s_ap_cfg);
    }
    led_status_set_setup(true);
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED)
    {
        wifi_event_sta_disconnected_t *disc = (wifi_event_sta_disconnected_t *)event_data;
        char err[32];
        bool has_ssid = false;
        snprintf(err, sizeof(err), "reason:%d", (int)disc->reason);
        set_sta_error(err);
        state_lock();
        s_sta_connected = false;
        s_sta_connecting = false;
        strncpy(s_sta_ip, "0.0.0.0", sizeof(s_sta_ip));
        state_unlock();
        if (s_sta_timer)
            esp_timer_stop(s_sta_timer);
        if (s_sta_only_mode)
        {
            led_status_set_wifi(false);
            cfg_lock();
            has_ssid = (s_cfg.sta_ssid[0] != '\0');
            cfg_unlock();
            if (has_ssid)
                schedule_sta_recovery();
            return;
        }
        if (s_ap_cfg_valid)
        {
            esp_wifi_set_mode(WIFI_MODE_AP);
            esp_wifi_set_config(WIFI_IF_AP, &s_ap_cfg);
        }
        led_status_set_setup(true);
        return;
    }
    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP)
    {
        ip_event_got_ip_t *evt = (ip_event_got_ip_t *)event_data;
        char ip_str[16];
        esp_ip4addr_ntoa(&evt->ip_info.ip, ip_str, sizeof(ip_str));
        state_lock();
        strncpy(s_sta_ip, ip_str, sizeof(s_sta_ip));
        s_sta_ip[sizeof(s_sta_ip) - 1] = '\0';
        s_sta_connected = true;
        s_sta_connecting = false;
        s_sta_error[0] = '\0';
        state_unlock();
        wifi_ap_record_t ap_info;
        if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK)
        {
            state_lock();
            s_sta_rssi = ap_info.rssi;
            state_unlock();
        }
        if (s_sta_timer)
            esp_timer_stop(s_sta_timer);
        if (s_sta_recovery_timer)
            esp_timer_stop(s_sta_recovery_timer);
        state_lock();
        s_sta_recovery_pending = false;
        s_sta_recovery_running = false;
        state_unlock();
        cfg_lock();
        strncpy(s_cfg.last_sta_ip, ip_str, sizeof(s_cfg.last_sta_ip));
        s_cfg.last_sta_ip[sizeof(s_cfg.last_sta_ip) - 1] = '\0';
        config_save(&s_cfg);
        uint16_t port = s_cfg.web_port ? s_cfg.web_port : 8080;
        bool boot_sta = (s_cfg.wifi_boot_mode == WIFI_BOOT_STA);
        cfg_unlock();
        update_mdns_name();
        setup_mdns_start(port);
        if (s_http && port != s_http_port)
        {
            httpd_stop(s_http);
            s_http = NULL;
            s_http_port = 0;
        }
        setup_http_start();
        if (boot_sta)
        {
            s_sta_only_mode = true;
            s_active = false;
        }
        esp_wifi_set_mode(WIFI_MODE_STA);
        led_status_set_wifi(true);
        led_status_set_setup(false);
        return;
    }
}

static esp_err_t setup_wifi_init_base(void)
{
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        return err;
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE)
        return err;
    if (!s_wifi_inited)
    {
        wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
        err = esp_wifi_init(&cfg);
        if (err != ESP_OK)
            return err;
        s_wifi_inited = true;
    }
    if (!s_handlers_registered)
    {
        esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
        esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);
        s_handlers_registered = true;
    }
    return ESP_OK;
}

static esp_err_t setup_wifi_start(void)
{
    esp_err_t err = setup_wifi_init_base();
    if (err != ESP_OK)
        return err;
    if (!s_ap_netif)
    {
        s_ap_netif = esp_netif_create_default_wifi_ap();
        if (!s_ap_netif)
            return ESP_FAIL;
    }
    if (!s_sta_netif)
    {
        s_sta_netif = esp_netif_create_default_wifi_sta();
        if (!s_sta_netif)
            return ESP_FAIL;
    }
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_ap_ssid, sizeof(s_ap_ssid), "E-WiMill-%02X%02X", mac[4], mac[5]);
    memset(&s_ap_cfg, 0, sizeof(s_ap_cfg));
    strncpy((char *)s_ap_cfg.ap.ssid, s_ap_ssid, sizeof(s_ap_cfg.ap.ssid));
    s_ap_cfg.ap.ssid_len = strlen(s_ap_ssid);
    strncpy((char *)s_ap_cfg.ap.password, AP_PASS, sizeof(s_ap_cfg.ap.password));
    s_ap_cfg.ap.max_connection = 4;
    s_ap_cfg.ap.channel = 1;
    s_ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
    if (strlen(AP_PASS) == 0)
        s_ap_cfg.ap.authmode = WIFI_AUTH_OPEN;
    s_ap_cfg_valid = true;
    err = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (err != ESP_OK)
        return err;
    err = esp_wifi_set_config(WIFI_IF_AP, &s_ap_cfg);
    if (err != ESP_OK)
        return err;
    err = esp_wifi_start();
    if (err != ESP_OK)
        return err;
    esp_netif_ip_info_t ip;
    if (s_ap_netif && esp_netif_get_ip_info(s_ap_netif, &ip) == ESP_OK)
    {
        esp_ip4addr_ntoa(&ip.ip, s_ap_ip, sizeof(s_ap_ip));
    }
    else
    {
        strncpy(s_ap_ip, "192.168.4.1", sizeof(s_ap_ip));
        s_ap_ip[sizeof(s_ap_ip) - 1] = '\0';
    }
    cfg_lock();
    uint16_t port = s_cfg.web_port ? s_cfg.web_port : 8080;
    cfg_unlock();
    ESP_LOGI(TAG, "AP started: SSID=%s PASS=%s IP=%s PORT=%u", s_ap_ssid, AP_PASS, s_ap_ip, port);
    s_sta_only_mode = false;
    led_status_set_wifi(true);
    return ESP_OK;
}

static esp_err_t setup_sta_only_start(void)
{
    esp_err_t err = setup_wifi_init_base();
    if (err != ESP_OK)
        return err;
    if (!s_sta_netif)
    {
        s_sta_netif = esp_netif_create_default_wifi_sta();
        if (!s_sta_netif)
            return ESP_FAIL;
    }
    s_sta_only_mode = true;
    led_status_set_wifi(false);
    if (!start_sta_connect_async())
        return ESP_ERR_INVALID_STATE;
    return ESP_OK;
}

static const char *wifi_auth_mode_name(wifi_auth_mode_t mode)
{
    switch (mode)
    {
    case WIFI_AUTH_OPEN:
        return "OPEN";
    case WIFI_AUTH_WEP:
        return "WEP";
    case WIFI_AUTH_WPA_PSK:
        return "WPA";
    case WIFI_AUTH_WPA2_PSK:
        return "WPA2";
    case WIFI_AUTH_WPA_WPA2_PSK:
        return "WPA/WPA2";
    case WIFI_AUTH_WPA2_ENTERPRISE:
        return "WPA2-ENT";
    case WIFI_AUTH_WPA3_PSK:
        return "WPA3";
    case WIFI_AUTH_WPA2_WPA3_PSK:
        return "WPA2/WPA3";
    case WIFI_AUTH_WAPI_PSK:
        return "WAPI";
    default:
        return "UNKNOWN";
    }
}

static esp_err_t ensure_wifi_scan_mode(void)
{
    wifi_mode_t mode = WIFI_MODE_NULL;
    esp_err_t err = esp_wifi_get_mode(&mode);
    if (err != ESP_OK)
        return err;

    if (mode == WIFI_MODE_STA || mode == WIFI_MODE_APSTA)
        return ESP_OK;

    if (mode == WIFI_MODE_AP)
    {
        if (!s_sta_netif)
        {
            s_sta_netif = esp_netif_create_default_wifi_sta();
            if (!s_sta_netif)
                return ESP_FAIL;
        }
        return esp_wifi_set_mode(WIFI_MODE_APSTA);
    }

    return ESP_ERR_INVALID_STATE;
}

static int select_best_visible_wifi_profile(wimill_config_t *cfg_snapshot, int *out_rssi)
{
    enum
    {
        WIFI_SCAN_LIMIT = 24
    };
    wifi_ap_record_t records[WIFI_SCAN_LIMIT];
    uint16_t count = WIFI_SCAN_LIMIT;
    int best_index = -1;
    int best_rssi = -127;
    esp_err_t err;

    if (!cfg_snapshot)
        return -1;

    err = ensure_wifi_scan_mode();
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "recovery scan mode failed: %s", esp_err_to_name(err));
        return -1;
    }

    led_status_set_wifi_scan(true);
    err = esp_wifi_scan_start(NULL, true);
    if (err != ESP_OK)
    {
        led_status_set_wifi_scan(false);
        ESP_LOGW(TAG, "recovery scan start failed: %s", esp_err_to_name(err));
        return -1;
    }

    memset(records, 0, sizeof(records));
    err = esp_wifi_scan_get_ap_records(&count, records);
    led_status_set_wifi_scan(false);
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "recovery scan read failed: %s", esp_err_to_name(err));
        return -1;
    }

    for (uint16_t i = 0; i < count; ++i)
    {
        const char *ssid = (const char *)records[i].ssid;
        if (!ssid || ssid[0] == '\0')
            continue;
        for (int p = 0; p < CONFIG_WIFI_PROFILE_MAX; ++p)
        {
            const wifi_profile_t *profile = &cfg_snapshot->wifi_profiles[p];
            if (!profile->valid || profile->ssid[0] == '\0')
                continue;
            if (strcmp(profile->ssid, ssid) != 0)
                continue;
            if (profile->has_preferred_bssid &&
                memcmp(profile->preferred_bssid, records[i].bssid, sizeof(profile->preferred_bssid)) != 0)
                continue;
            if (best_index < 0 || records[i].rssi > best_rssi)
            {
                best_index = p;
                best_rssi = records[i].rssi;
            }
        }
    }

    if (out_rssi)
        *out_rssi = best_rssi;
    return best_index;
}

static esp_err_t sta_connect_start(void)
{
    cfg_lock();
    char ssid[CONFIG_STA_SSID_LEN];
    char psk[CONFIG_STA_PSK_LEN];
    uint8_t preferred_bssid[6] = {0};
    bool has_preferred_bssid = false;
    strncpy(ssid, s_cfg.sta_ssid, sizeof(ssid));
    ssid[sizeof(ssid) - 1] = '\0';
    strncpy(psk, s_cfg.sta_psk, sizeof(psk));
    psk[sizeof(psk) - 1] = '\0';
    if (s_cfg.wifi_profile_active < CONFIG_WIFI_PROFILE_MAX) {
        const wifi_profile_t *profile = &s_cfg.wifi_profiles[s_cfg.wifi_profile_active];
        if (profile->valid && profile->has_preferred_bssid) {
            memcpy(preferred_bssid, profile->preferred_bssid, sizeof(preferred_bssid));
            has_preferred_bssid = true;
        }
    }
    cfg_unlock();
    if (ssid[0] == '\0')
    {
        set_sta_error("ssid_empty");
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_sta_netif)
    {
        s_sta_netif = esp_netif_create_default_wifi_sta();
        if (!s_sta_netif)
            return ESP_FAIL;
    }
    wifi_config_t sta_cfg = {0};
    strncpy((char *)sta_cfg.sta.ssid, ssid, sizeof(sta_cfg.sta.ssid));
    strncpy((char *)sta_cfg.sta.password, psk, sizeof(sta_cfg.sta.password));
    sta_cfg.sta.scan_method = WIFI_FAST_SCAN;
    sta_cfg.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
    if (has_preferred_bssid) {
        memcpy(sta_cfg.sta.bssid, preferred_bssid, sizeof(preferred_bssid));
        sta_cfg.sta.bssid_set = 1;
    }
    esp_err_t err = esp_wifi_set_mode(s_sta_only_mode ? WIFI_MODE_STA : WIFI_MODE_APSTA);
    if (err != ESP_OK)
        return err;
    if (!s_sta_only_mode && s_ap_cfg_valid)
        esp_wifi_set_config(WIFI_IF_AP, &s_ap_cfg);
    err = esp_wifi_set_config(WIFI_IF_STA, &sta_cfg);
    if (err != ESP_OK)
        return err;
    if (s_sta_only_mode)
    {
        esp_err_t start_err = esp_wifi_start();
        if (start_err != ESP_OK && start_err != ESP_ERR_WIFI_CONN && start_err != ESP_ERR_INVALID_STATE)
            return start_err;
    }
    esp_wifi_disconnect();
    err = esp_wifi_connect();
    if (err != ESP_OK)
        return err;
    state_lock();
    s_sta_connecting = true;
    s_sta_connected = false;
    strncpy(s_sta_ip, "0.0.0.0", sizeof(s_sta_ip));
    s_sta_error[0] = '\0';
    s_sta_rssi = 0;
    state_unlock();
    if (!s_sta_timer)
    {
        const esp_timer_create_args_t args = {.callback = sta_connect_timeout_cb, .name = "sta_timeout", .skip_unhandled_events = true};
        esp_timer_create(&args, &s_sta_timer);
    }
    if (s_sta_timer)
    {
        esp_timer_stop(s_sta_timer);
        esp_timer_start_once(s_sta_timer, (uint64_t)STA_CONNECT_TIMEOUT_MS * 1000ULL);
    }
    return ESP_OK;
}

static void sta_connect_task(void *arg)
{
    (void)arg;
    sta_connect_start();
    state_lock();
    s_sta_task_running = false;
    state_unlock();
    vTaskDelete(NULL);
}

static bool start_sta_connect_async(void)
{
    state_lock();
    if (s_sta_task_running || s_sta_connecting)
    {
        state_unlock();
        return false;
    }
    s_sta_task_running = true;
    state_unlock();
    if (xTaskCreate(sta_connect_task, "sta_connect", 4096, NULL, 6, NULL) != pdPASS)
    {
        state_lock();
        s_sta_task_running = false;
        state_unlock();
        return false;
    }
    return true;
}

static void sta_recovery_task(void *arg)
{
    (void)arg;
    wimill_config_t next;
    int best_index = -1;
    int best_rssi = -127;
    bool has_ssid = false;

    cfg_lock();
    next = s_cfg;
    has_ssid = (next.sta_ssid[0] != '\0');
    cfg_unlock();

    if (has_ssid)
    {
        best_index = select_best_visible_wifi_profile(&next, &best_rssi);
        if (best_index >= 0 && best_index < CONFIG_WIFI_PROFILE_MAX && next.wifi_profile_active != best_index)
        {
            if (config_wifi_profile_activate(&next, (uint8_t)best_index) == ESP_OK && config_save(&next) == ESP_OK)
            {
                cfg_lock();
                s_cfg = next;
                cfg_unlock();
                ESP_LOGI(TAG, "STA recovery switched to profile %d (%s, RSSI=%d)", best_index, next.sta_ssid, best_rssi);
            }
        }
        else if (best_index >= 0)
        {
            ESP_LOGI(TAG, "STA recovery retrying active profile %d (%s, RSSI=%d)",
                     (int)next.wifi_profile_active, next.sta_ssid, best_rssi);
        }
        else
        {
            ESP_LOGW(TAG, "STA recovery found no visible saved networks, retrying active profile");
        }

        start_sta_connect_async();
    }

    state_lock();
    s_sta_recovery_running = false;
    s_sta_recovery_pending = false;
    state_unlock();
    vTaskDelete(NULL);
}

static void sta_recovery_timer_cb(void *arg)
{
    (void)arg;
    state_lock();
    if (s_sta_recovery_running)
    {
        state_unlock();
        return;
    }
    s_sta_recovery_running = true;
    state_unlock();

    if (xTaskCreate(sta_recovery_task, "sta_recovery", 6144, NULL, 5, NULL) != pdPASS)
    {
        state_lock();
        s_sta_recovery_running = false;
        s_sta_recovery_pending = false;
        state_unlock();
    }
}

static void schedule_sta_recovery(void)
{
    bool busy = false;
    state_lock();
    busy = s_sta_recovery_pending || s_sta_recovery_running;
    if (!busy)
        s_sta_recovery_pending = true;
    state_unlock();
    if (busy)
        return;

    if (!s_sta_recovery_timer)
    {
        const esp_timer_create_args_t args = {
            .callback = sta_recovery_timer_cb,
            .name = "sta_recover",
            .skip_unhandled_events = true};
        esp_timer_create(&args, &s_sta_recovery_timer);
    }
    if (s_sta_recovery_timer)
    {
        esp_timer_stop(s_sta_recovery_timer);
        esp_timer_start_once(s_sta_recovery_timer, 1500 * 1000ULL);
    }
}

static void apply_timer_cb(void *arg)
{
    (void)arg;
    start_sta_connect_async();
}

static void schedule_sta_connect(void)
{
    s_sta_only_mode = false;
    if (!s_apply_timer)
    {
        const esp_timer_create_args_t args = {.callback = apply_timer_cb, .name = "sta_apply", .skip_unhandled_events = true};
        esp_timer_create(&args, &s_apply_timer);
    }
    esp_timer_stop(s_apply_timer);
    esp_timer_start_once(s_apply_timer, 200 * 1000ULL);
}

esp_err_t setup_mode_request_sta_restart(void)
{
    esp_err_t err = ESP_OK;
    bool has_ssid = false;

    cfg_lock();
    has_ssid = (s_cfg.sta_ssid[0] != '\0');
    if (has_ssid)
    {
        s_cfg.wifi_boot_mode = WIFI_BOOT_STA;
        err = config_save(&s_cfg);
    }
    cfg_unlock();

    if (!has_ssid)
        return ESP_ERR_INVALID_STATE;
    if (err != ESP_OK)
        return err;

    ESP_LOGI(TAG, "Restarting into STA mode");
    return schedule_reboot_ms(500);
}

static void url_decode(char *dst, size_t dst_len, const char *src)
{
    size_t di = 0, si = 0;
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

static bool read_json_body(httpd_req_t *req, char *buf, size_t buf_len)
{
    int total = req->content_len;
    int received = 0;
    if (!buf || buf_len == 0 || total <= 0 || (size_t)total >= buf_len)
    {
        return false;
    }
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

static bool json_get_string_value(const char *body, const char *key, char *out, size_t out_len)
{
    char pattern[32];
    const char *p = NULL;
    const char *end = NULL;
    size_t len = 0;
    if (!body || !key || !out || out_len == 0)
    {
        return false;
    }
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    p = strstr(body, pattern);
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
    if (*p != '"')
    {
        return false;
    }
    p++;
    end = strchr(p, '"');
    if (!end)
    {
        return false;
    }
    len = (size_t)(end - p);
    if (len + 1 > out_len)
    {
        return false;
    }
    memcpy(out, p, len);
    out[len] = '\0';
    return true;
}

static bool json_get_int_value(const char *body, const char *key, int *out)
{
    char pattern[32];
    const char *p = NULL;
    char raw[16];
    size_t len = 0;
    char *end = NULL;
    long val = 0;
    if (!body || !key || !out)
    {
        return false;
    }
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);
    p = strstr(body, pattern);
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
    while (p[len] && p[len] != ',' && p[len] != '}' && !isspace((unsigned char)p[len]))
    {
        len++;
    }
    if (len == 0 || len >= sizeof(raw))
    {
        return false;
    }
    memcpy(raw, p, len);
    raw[len] = '\0';
    val = strtol(raw, &end, 10);
    if (end == raw || *end != '\0')
    {
        return false;
    }
    *out = (int)val;
    return true;
}

static void apply_active_sta_profile(wimill_config_t *cfg)
{
    if (!cfg)
    {
        return;
    }
    if (cfg->sta_ssid[0] == '\0')
    {
        cfg->wifi_profile_active = 0xFF;
        config_normalize(cfg);
        return;
    }
    config_wifi_profile_upsert(cfg, cfg->sta_ssid, cfg->sta_psk, NULL);
}

static bool apply_config_form(const char *body, char *err, size_t err_len)
{
    bool ok = true;
    char *tmp = strdup(body);
    if (!tmp)
        return false;
    wimill_config_t next;
    cfg_lock();
    next = s_cfg;
    cfg_unlock();
    char *saveptr = NULL;
    for (char *pair = strtok_r(tmp, "&", &saveptr); pair; pair = strtok_r(NULL, "&", &saveptr))
    {
        char *eq = strchr(pair, '=');
        if (!eq)
            continue;
        *eq = '\0';
        char key[32] = {0}, val[96] = {0};
        url_decode(key, sizeof(key), pair);
        url_decode(val, sizeof(val), eq + 1);
        if (strcmp(key, "device_name") == 0)
            strncpy(next.dev_name, val, sizeof(next.dev_name));
        else if (strcmp(key, "sta_ssid") == 0)
            strncpy(next.sta_ssid, val, sizeof(next.sta_ssid));
        else if (strcmp(key, "sta_psk") == 0)
            strncpy(next.sta_psk, val, sizeof(next.sta_psk));
        else if (strcmp(key, "web_port") == 0)
        {
            int port = atoi(val);
            if (port > 0 && port < 65536)
                next.web_port = (uint16_t)port;
        }
        else if (strcmp(key, "server_url") == 0)
        {
            if (val[0] != '\0')
                strncpy(next.server_url, val, sizeof(next.server_url));
            else
                strncpy(next.server_url, CONFIG_SERVER_URL_DEFAULT, sizeof(next.server_url));
        }
        else if (strcmp(key, "poll_interval_sec") == 0)
        {
            int poll_sec = atoi(val);
            if (poll_sec > 0)
                next.poll_interval_sec = poll_sec;
            else
                next.poll_interval_sec = CONFIG_POLL_INTERVAL_DEFAULT;
        }
        else if (strcmp(key, "server_enabled") == 0)
        {
            if (strcmp(val, "0") == 0 || strcmp(val, "false") == 0 || strcmp(val, "off") == 0)
                next.server_enabled = 0;
            else
                next.server_enabled = 1;
        }
        else if (strcmp(key, "wifi_boot") == 0)
        {
            if (strcmp(val, "sta") == 0)
                next.wifi_boot_mode = WIFI_BOOT_STA;
            else
                next.wifi_boot_mode = WIFI_BOOT_AP;
        }
    }
    next.dev_name[sizeof(next.dev_name) - 1] = '\0';
    next.sta_ssid[sizeof(next.sta_ssid) - 1] = '\0';
    next.sta_psk[sizeof(next.sta_psk) - 1] = '\0';
    next.last_sta_ip[sizeof(next.last_sta_ip) - 1] = '\0';
    next.server_url[sizeof(next.server_url) - 1] = '\0';
    apply_active_sta_profile(&next);
    if (config_save(&next) == ESP_OK)
    {
        cfg_lock();
        s_cfg = next;
        cfg_unlock();
        update_mdns_name();
    }
    else
    {
        ok = false;
        if (err)
            strncpy(err, "save_failed", err_len);
    }
    free(tmp);
    return ok;
}

// --- HTML & RESOURCES (NEON CNC THEME) ---

static const char k_index_html[] =
    "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"UTF-8\">"
    "<meta name=\"viewport\" content=\"width=device-width, initial-scale=1.0\">"
    "<title>NEON CNC CONTROL</title><style>"
    ":root{--bg:#050510;--grid:rgba(0,255,255,0.1);--cyan:#00f3ff;--pink:#ff00ff;"
    "--red:#ff3333;--green:#33ff33;--glass:rgba(0,20,40,0.7);}"
    "body{margin:0;padding:20px;background-color:var(--bg);background-image:"
    "linear-gradient(var(--grid) 1px,transparent 1px),linear-gradient(90deg,var(--grid) 1px,transparent 1px);"
    "background-size:30px 30px;color:var(--cyan);font-family:'Courier New',monospace;font-weight:bold;"
    "min-height:100vh;box-sizing:border-box;overflow-x:hidden;}"
    "body::after{content:\"\";position:fixed;top:0;left:0;width:100vw;height:100vh;background:"
    "repeating-linear-gradient(0deg,rgba(0,0,0,0.15),rgba(0,0,0,0.15) 1px,transparent 1px,transparent 2px);"
    "pointer-events:none;z-index:999;}"
    ".container{max-width:750px;margin:0 auto;border:2px solid var(--cyan);box-shadow:0 0 15px var(--cyan),"
    "inset 0 0 20px rgba(0,243,255,0.2);background:var(--glass);backdrop-filter:blur(5px);padding:20px;"
    "border-radius:4px;position:relative;}"
    "header{display:flex;justify-content:space-between;align-items:center;border-bottom:2px solid var(--cyan);"
    "padding-bottom:15px;margin-bottom:20px;}h1{margin:0;text-transform:uppercase;letter-spacing:4px;"
    "text-shadow:2px 2px 0px var(--pink);font-size:1.5rem;}"
    ".sys-status{font-size:0.9rem;text-align:right;}.status-badge{display:inline-block;padding:2px 8px;"
    "background:#000;border:1px solid currentColor;}"
    ".status-ok{color:var(--green);box-shadow:0 0 5px var(--green);}"
    ".status-warn{color:var(--red);box-shadow:0 0 5px var(--red);animation:blink 1s infinite;}"
    ".tabs{display:flex;gap:10px;margin-bottom:20px;}.tab-btn{flex:1;background:transparent;border:1px solid var(--cyan);"
    "color:var(--cyan);padding:10px;cursor:pointer;text-transform:uppercase;font-family:inherit;font-weight:bold;"
    "transition:0.2s;box-shadow:0 0 5px var(--cyan);}.tab-btn:hover{background:rgba(0,243,255,0.1);"
    "transform:translateY(-2px);}.tab-btn.active{background:var(--cyan);color:#000;box-shadow:0 0 15px var(--cyan);}"
    ".view{display:none;}.view.active{display:block;}"
    ".diag-table{width:100%;border-collapse:collapse;margin-top:10px;}"
    ".diag-table td,.diag-table th{border:1px solid var(--cyan);padding:8px;text-align:left;}"
    ".diag-table th{background:rgba(0,243,255,0.2);text-transform:uppercase;}.val-ok{color:var(--green);}"
    ".val-num{color:var(--pink);}.val-err{color:var(--red);}"
    ".cfg-box{padding:15px;border:1px solid var(--grid);margin-top:15px;}"
    ".cfg-input{background:black;border:1px solid var(--cyan);color:var(--cyan);font-family:inherit;"
    "padding:5px;width:100%;box-sizing:border-box;margin-bottom:10px;}"
    ".mini-toolbar{display:flex;flex-wrap:wrap;gap:8px;margin-top:8px;}"
    ".mini-toolbar .btn{flex:1 1 150px;min-width:120px;}"
    ".wifi-profiles{margin-top:10px;border:1px solid rgba(0,243,255,0.22);background:rgba(0,0,0,0.22);}"
    ".wifi-profiles th{border-bottom:1px solid rgba(0,243,255,0.35);background:rgba(0,243,255,0.04);}"
    ".wifi-profiles td{border-bottom:1px solid rgba(0,243,255,0.16);}"
    ".wifi-profiles tr.active td:first-child{color:var(--green);}"
    ".wifi-profiles tr.selected{box-shadow:inset 0 0 0 1px rgba(255,0,255,0.45);}"
    ".wifi-scan-cards{display:none;gap:10px;flex-direction:column;margin-top:10px;}"
    ".wifi-scan-card{border:1px solid rgba(0,243,255,0.3);background:rgba(0,0,0,0.22);padding:10px 12px;box-shadow:inset 0 0 12px rgba(0,243,255,0.08);}"
    ".wifi-scan-top{display:flex;justify-content:space-between;gap:10px;align-items:flex-start;margin-bottom:8px;}"
    ".wifi-scan-ssid{color:var(--cyan);word-break:break-word;flex:1 1 auto;}"
    ".wifi-scan-rssi{color:var(--pink);white-space:nowrap;}"
    ".wifi-scan-meta{display:grid;grid-template-columns:auto 1fr;gap:4px 10px;font-size:0.82rem;color:rgba(0,243,255,0.8);}"
    ".wifi-scan-meta span:nth-child(odd){color:rgba(0,243,255,0.55);}"
    "@media (max-width:640px){body{padding:10px;}.container{padding:14px;}.wifi-scan-table{display:none;}.wifi-scan-cards{display:flex;}}"
    "/* NEW UI STYLES */"
    ".toolbar{display:flex;flex-wrap:wrap;gap:10px;align-items:stretch;margin-bottom:15px;padding:10px;"
    "border:1px dashed var(--cyan);background:rgba(0,0,0,0.3);width:100%;box-sizing:border-box;}"
    ".toolbar button:disabled{opacity:0.3;pointer-events:none;border-color:#555;color:#555;}"
    ".toolbar.disabled{opacity:0.3;pointer-events:none;}"
    ".btn{background:#000;border:1px solid var(--pink);color:var(--pink);padding:8px 12px;cursor:pointer;"
    "text-transform:uppercase;font-family:inherit;font-size:0.8rem;transition:0.2s;text-align:center;min-width:100px;}"
    ".btn-tile{flex:1 1 0;min-width:140px;}"
    ".btn:hover{background:var(--pink);color:#000;box-shadow:0 0 10px var(--pink);}"
    ".btn-main{border-color:var(--cyan);color:var(--cyan);}"
    ".btn-main:hover{background:var(--cyan);color:#000;box-shadow:0 0 10px var(--cyan);}"
    ".btn-danger{border-color:var(--red);color:var(--red);min-width:100px;}"
    ".btn-danger:hover{background:var(--red);color:#000;box-shadow:0 0 10px var(--red);}"
    ".btn-danger:disabled{border-color:#555;color:#555;background:transparent;box-shadow:none;}"
    ".storage-panel{margin:14px 0;padding:14px;border:1px solid rgba(0,243,255,0.35);"
    "background:linear-gradient(180deg,rgba(0,22,38,0.78),rgba(0,8,20,0.62));"
    "box-shadow:inset 0 0 18px rgba(0,243,255,0.08),0 0 10px rgba(0,243,255,0.08);}"
    ".storage-panel-title{display:inline-block;margin:0 0 10px 0;padding:0 10px 4px 0;"
    "border-bottom:1px solid currentColor;letter-spacing:1px;text-transform:uppercase;}"
    ".storage-drop-panel{border-color:rgba(0,243,255,0.45);"
    "background:linear-gradient(180deg,rgba(0,26,44,0.84),rgba(0,10,20,0.68));"
    "box-shadow:inset 0 0 22px rgba(0,243,255,0.12),0 0 12px rgba(0,243,255,0.10);}"
    ".storage-queue-panel{border-color:rgba(255,0,255,0.45);"
    "background:linear-gradient(180deg,rgba(36,0,36,0.42),rgba(10,6,22,0.80));"
    "box-shadow:inset 0 0 24px rgba(255,0,255,0.10),0 0 12px rgba(255,0,255,0.08);}"
    ".storage-queue-panel .storage-panel-title{color:var(--pink);}"
    "#dropZone{border:2px dashed var(--cyan);padding:34px 24px;text-align:center;margin:0;"
    "color:rgba(0,243,255,0.72);transition:0.3s;cursor:pointer;background-color:rgba(0,243,255,0.05);"
    "background-image:linear-gradient(rgba(0,243,255,0.04) 1px,transparent 1px),"
    "linear-gradient(90deg,rgba(0,243,255,0.04) 1px,transparent 1px);background-size:18px 18px;"
    "box-shadow:inset 0 0 0 1px rgba(0,243,255,0.14),inset 0 0 26px rgba(0,243,255,0.08);"
    "letter-spacing:1px;text-shadow:0 0 8px rgba(0,243,255,0.25);}"
    "#dropZone.hover{background:rgba(0,243,255,0.14);color:var(--cyan);border-style:solid;"
    "box-shadow:inset 0 0 28px rgba(0,243,255,0.22),0 0 18px rgba(0,243,255,0.18);}"
    /* Progress Bar styles update */
    ".progress-container{display:none;flex-direction:row;align-items:center;gap:10px;margin-bottom:20px;"
    "background:#000;padding:5px;border:1px solid var(--cyan);}"
    ".progress-track{flex-grow:1;height:20px;background:#111;position:relative;}"
    ".progress-bar{height:100%;width:0%;background:repeating-linear-gradient(45deg,var(--pink),var(--pink) 10px,"
    "#d600d6 10px,#d600d6 20px);box-shadow:0 0 10px var(--pink);transition:width 0.2s linear;}"
    ".progress-text{position:absolute;width:100%;text-align:center;top:0;line-height:20px;color:#fff;"
    "text-shadow:1px 1px 0 #000;font-size:0.8rem;pointer-events:none;}"
    ".btn-cancel{flex-shrink:0;border:1px solid var(--red);color:var(--red);background:transparent;"
    "font-weight:bold;cursor:pointer;padding:0 15px;height:24px;font-size:0.8rem;font-family:inherit;}"
    ".btn-cancel:hover{background:var(--red);color:#000;}"
    /* File list updates */
    ".file-list{width:100%;border-collapse:collapse;table-layout:fixed;}.file-list th{text-align:left;border-bottom:2px solid var(--cyan);"
    "padding:8px 10px;}.file-list td{padding:8px 10px;border-bottom:1px solid rgba(0,243,255,0.3);cursor:pointer;"
    "white-space:normal;word-break:break-word;}"
    "#filesView{overflow-x:hidden;}"
    ".file-list th:last-child,.file-list td:last-child{text-align:right;}"
    ".file-list tr.recent-sync{background:rgba(0,255,157,0.16);box-shadow:inset 0 0 0 1px rgba(0,255,157,0.45);}"
    ".file-list tr:hover{background:var(--cyan);color:#000;}.file-list tr.selected{background:var(--cyan);color:#000;text-shadow:none;font-weight:bold;}"
    ".queue-table-wrap{margin-top:10px;border:1px solid rgba(255,0,255,0.28);background:rgba(22,0,28,0.28);}"
    ".file-list.queue-list th{border-bottom:2px solid rgba(255,0,255,0.55);background:rgba(255,0,255,0.06);}"
    ".file-list.queue-list td{border-bottom:1px solid rgba(255,0,255,0.18);}"
    ".file-list.queue-list tr:hover,.file-list.queue-list tr.selected{background:rgba(255,0,255,0.88);color:#000;}"
    ".banner-warn{display:none;border:2px solid var(--red);padding:15px;background:rgba(50,0,0,0.5);color:var(--red);"
    "text-align:center;box-shadow:0 0 15px var(--red);margin-bottom:15px;animation:blink 1s infinite alternate;}"
    ".usb-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(160px,1fr));gap:10px;margin-bottom:15px;}"
    ".usb-card{border:1px solid var(--cyan);padding:10px;background:rgba(0,0,0,0.35);min-height:82px;}"
    ".usb-card .label{font-size:0.75rem;color:rgba(0,243,255,0.7);margin-bottom:6px;display:block;}"
    ".usb-card .value{font-size:1rem;color:var(--pink);word-break:break-word;}"
    ".usb-actions{display:flex;flex-wrap:wrap;gap:10px;margin-bottom:15px;}"
    ".usb-actions .btn{flex:1 1 180px;}"
    ".usb-events{max-height:340px;overflow:auto;border:1px solid var(--cyan);background:rgba(0,0,0,0.35);}"
    ".usb-events table{width:100%;border-collapse:collapse;table-layout:fixed;}"
    ".usb-events th,.usb-events td{border-bottom:1px solid rgba(0,243,255,0.2);padding:8px;vertical-align:top;word-break:break-word;}"
    ".usb-events th{position:sticky;top:0;background:#02121f;z-index:1;}"
    "@keyframes blink{from{opacity:1;}to{opacity:0.7;}}"
    "</style></head><body>"
    "<div class=\"container\">"
    "<header><h1>WiMill <span style=\"color:var(--pink)\">//</span> CNC</h1>"
    "<div class=\"sys-status\">SYSTEM: <span id=\"stSys\" class=\"status-badge\">...</span><br>"
    "USB LINK: <span id=\"stUsb\" class=\"status-badge\">...</span></div></header>"
    "<div class=\"tabs\"><button id=\"tabSetup\" class=\"tab-btn active\" onclick=\"setTab('setup')\">SYSTEM</button>"
    "<button id=\"tabFiles\" class=\"tab-btn\" onclick=\"setTab('files')\">STORAGE</button>"
    "<button id=\"tabUsb\" class=\"tab-btn\" onclick=\"setTab('usb')\">USB LOG</button></div>"
    "<div id=\"setupView\" class=\"view active\">"
    "<h3 style=\"border-bottom:1px solid var(--pink);display:inline-block;\">DIAGNOSTICS</h3>"
    "<table class=\"diag-table\">"
    "<tr><th>Parameter</th><th>Value</th></tr>"
    "<tr><td>Device Name</td><td id=\"valDevName\" class=\"val-num\">-</td></tr>"
    "<tr><td>Wi-Fi SSID</td><td id=\"valSsid\" class=\"val-ok\">-</td></tr>"
    "<tr><td>BSSID</td><td id=\"valBssid\" class=\"val-num\">-</td></tr>"
    "<tr><td>IP Address</td><td id=\"valIp\" class=\"val-num\">-</td></tr>"
    "<tr><td>Last Known IP</td><td id=\"valLastIp\" class=\"val-num\">-</td></tr>"
    "<tr><td>Signal (RSSI)</td><td id=\"valRssi\" class=\"val-num\">-</td></tr>"
    "<tr><td>Uptime</td><td id=\"valUptime\" class=\"val-num\">-</td></tr>"
    "<tr><td>SD Card</td><td id=\"valSd\" class=\"val-ok\">-</td></tr>"
    "</table><br>"
    "<h3 style=\"border-bottom:1px solid var(--pink);display:inline-block;\">CONFIGURATION</h3>"
    "<form id=\"cfgForm\" class=\"cfg-box\">"
    "<label>DEVICE NAME</label><input id=\"device_name\" name=\"device_name\" class=\"cfg-input\">"
    "<label>CURRENT STA SSID</label><input id=\"sta_ssid\" name=\"sta_ssid\" class=\"cfg-input\">"
    "<label>CURRENT STA PASSWORD</label><input id=\"sta_psk\" name=\"sta_psk\" type=\"password\" class=\"cfg-input\">"
    "<label>WEB PORT</label><input id=\"web_port\" name=\"web_port\" type=\"number\" class=\"cfg-input\">"
    "<label>SERVER URL</label><input id=\"server_url\" name=\"server_url\" class=\"cfg-input\">"
    "<label>SERVER CLIENT</label><select id=\"server_enabled\" name=\"server_enabled\" class=\"cfg-input\" style=\"background:black;\">"
    "<option value=\"1\">ENABLED</option><option value=\"0\">DISABLED</option></select>"
    "<label>POLL INTERVAL (SEC)</label><input id=\"poll_interval_sec\" name=\"poll_interval_sec\" type=\"number\" min=\"1\" class=\"cfg-input\">"
    "<label>WIFI BOOT MODE</label><select id=\"wifi_boot\" name=\"wifi_boot\" class=\"cfg-input\" style=\"background:black;\">"
    "<option value=\"sta\">STA (AUTO CONNECT)</option><option value=\"ap\">AP (SETUP MODE)</option></select>"
    "<h3 style=\"border-bottom:1px solid var(--grid);display:inline-block;margin:14px 0 8px 0;\">SAVED NETWORKS</h3>"
    "<div style=\"color:rgba(0,243,255,0.65);font-size:0.82rem;margin-bottom:8px;\">APPLY SAVES CURRENT STA CREDENTIALS. BELOW YOU CAN SELECT OR DELETE SAVED NETWORKS.</div>"
    "<div class=\"mini-toolbar\">"
    "<button type=\"button\" id=\"btnWifiUse\" class=\"btn\" onclick=\"useWifiProfile()\" disabled>USE SELECTED</button>"
    "<button type=\"button\" id=\"btnWifiAuto\" class=\"btn\" onclick=\"clearWifiPin()\" disabled>AUTO AP</button>"
    "<button type=\"button\" id=\"btnWifiDel\" class=\"btn btn-danger\" onclick=\"deleteWifiProfile()\" disabled>DELETE SELECTED</button>"
    "</div>"
    "<table class=\"file-list wifi-profiles\"><thead><tr><th style=\"width:90px;\">STATE</th><th>SSID</th><th style=\"width:140px;\">AP LOCK</th></tr></thead><tbody id=\"wifiProfilesBody\">"
    "<tr><td colspan=\"3\" style=\"color:rgba(0,243,255,0.55);\">NO SAVED NETWORKS</td></tr>"
    "</tbody></table>"
    "<h3 style=\"border-bottom:1px solid var(--grid);display:inline-block;margin:14px 0 8px 0;\">VISIBLE NETWORKS</h3>"
    "<div class=\"mini-toolbar\">"
    "<button type=\"button\" id=\"btnWifiScan\" class=\"btn btn-main\" onclick=\"scanWifiNetworks()\">SCAN WI-FI</button>"
    "</div>"
    "<div id=\"wifiScanMsg\" style=\"color:rgba(0,243,255,0.65);font-size:0.82rem;margin-bottom:8px;\">PRESS SCAN TO VIEW AVAILABLE NETWORKS AND SIGNAL LEVEL.</div>"
    "<table class=\"file-list wifi-profiles wifi-scan-table\"><thead><tr><th>SSID</th><th style=\"width:90px;\">RSSI</th><th style=\"width:70px;\">CH</th><th style=\"width:120px;\">AUTH</th><th style=\"width:170px;\">BSSID</th><th style=\"width:90px;\">AP</th></tr></thead><tbody id=\"wifiScanBody\">"
    "<tr><td colspan=\"6\" style=\"color:rgba(0,243,255,0.55);\">SCAN NOT STARTED</td></tr>"
    "</tbody></table>"
    "<div id=\"wifiScanCards\" class=\"wifi-scan-cards\"><div class=\"wifi-scan-card\" style=\"color:rgba(0,243,255,0.55);\">SCAN NOT STARTED</div></div>"
    "<button type=\"submit\" class=\"btn btn-green\">APPLY SETTINGS</button><div id=\"saveMsg\"></div>"
    "</form></div>"
    "<div id=\"filesView\" class=\"view\">"
    "<div id=\"usbWarning\" class=\"banner-warn\">⚠ USB CONTROLLED BY HOST ⚠<br>FILE OPERATIONS LOCKED</div>"
    "<div style=\"display:flex;justify-content:space-between;margin-bottom:15px;background:rgba(255,0,255,0.1);padding:10px;border:1px solid var(--pink);\">"
    "<span>USB INTERFACE CONTROL:</span><div><button id=\"btnAttach\" class=\"btn\" onclick=\"usbAction('attach')\">MOUNT (ATTACH)</button>"
    "<button id=\"btnDetach\" class=\"btn btn-green\" onclick=\"usbAction('detach')\" style=\"display:none;\">EJECT (DETACH)</button></div></div>"
    /* PROGRESS BAR WITH CANCEL */
    "<div id=\"progressContainer\" class=\"progress-container\">"
    "<div class=\"progress-track\"><div id=\"progressBar\" class=\"progress-bar\"></div><div id=\"progressText\" class=\"progress-text\"></div></div>"
    "<button id=\"btnCancel\" class=\"btn-cancel\" onclick=\"cancelTransfer()\">[X] CANCEL</button>"
    "</div>"
    /* NEW TOOLBAR LAYOUT */
    "<div id=\"toolbar\" class=\"toolbar\">"
"<button id=\"btnUpload\" class=\"btn btn-main btn-tile\" onclick=\"triggerUpload()\">[↑] UPLOAD</button>"
"<button id=\"btnDown\" class=\"btn btn-tile\" onclick=\"fsDownload()\" disabled>[↓] DOWNLOAD</button>"
"<button id=\"btnRen\" class=\"btn btn-tile\" onclick=\"fsRename()\" disabled>[R] RENAME</button>"
"<button id=\"btnMkdir\" class=\"btn btn-main btn-tile\" onclick=\"fsMkdir()\">[+] NEW DIR</button>"
"<input id=\"fileInput\" type=\"file\" style=\"display:none\"></div>"
    /* PATH AND DELETE BUTTON ROW */
    "<div style=\"display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;border-bottom:1px solid var(--grid);padding-bottom:5px;\">"
    "<div>PATH: <span id=\"fsPath\" style=\"color:var(--pink)\">/</span></div>"
    "<button id=\"btnDel\" class=\"btn btn-danger\" onclick=\"fsDelete()\" disabled>[x] DELETE</button>"
    "</div>"
    "<div class=\"storage-panel storage-drop-panel\">"
    "<div id=\"dropZone\">>> DRAG & DROP G-CODE FILES HERE <<</div>"
    "</div>"
    "<div class=\"storage-panel storage-queue-panel\">"
    "<h3 class=\"storage-panel-title\">PENDING QUEUE</h3>"
    "<div class=\"kv\"><span>STATE</span><b id=\"queueState\">INACTIVE</b></div>"
    "<div class=\"kv\"><span>FILES</span><b id=\"queueFiles\">0</b></div>"
    "<div class=\"kv\"><span>BYTES</span><b id=\"queueBytes\">0 B</b></div>"
    "<div class=\"kv\"><span>BACKEND</span><b id=\"queueBackend\">PLANNED</b></div>"
    "<div class=\"queue-table-wrap\"><table class=\"file-list queue-list\"><thead><tr>"
    "<th>STATE</th><th>NAME</th><th>SIZE</th><th>DATE</th>"
    "</tr></thead><tbody id=\"queueBody\"><tr><td colspan=\"4\" style=\"color:var(--muted)\">QUEUE IS EMPTY</td></tr></tbody></table></div>"
    "</div>"
    "<table class=\"file-list\"><thead><tr>"
    "<th>TYPE</th>"
    "<th id=\"thName\" onclick=\"setSort('name')\">NAME</th>"
    "<th>SIZE</th>"
    "<th id=\"thDate\" onclick=\"setSort('date')\">DATE</th>"
    "</tr></thead><tbody id=\"fsBody\"></tbody></table>"
    "</div>"
    "<div id=\"usbView\" class=\"view\">"
    "<h3 style=\"border-bottom:1px solid var(--pink);display:inline-block;\">USB TRACE</h3>"
    "<div class=\"cfg-box\">"
    "<label>LOG MODE</label><select id=\"usbTraceMode\" class=\"cfg-input\" style=\"background:black;\">"
    "<option value=\"OFF\">OFF</option><option value=\"FULL\">FULL</option><option value=\"COMPACT\">COMPACT</option></select>"
    "<label>COMPACT INTERVAL (MS)</label><input id=\"usbTraceInterval\" type=\"number\" min=\"100\" max=\"10000\" class=\"cfg-input\">"
    "<button class=\"btn btn-main\" onclick=\"applyUsbTraceConfig()\">APPLY TRACE SETTINGS</button>"
    "<div id=\"usbTraceCfgMsg\" style=\"margin-top:8px;\"></div>"
    "</div>"
    "<div class=\"usb-actions\">"
    "<button id=\"btnUsbClear\" class=\"btn btn-danger\" onclick=\"clearUsbTrace()\">CLEAR RAM LOG</button>"
    "<button id=\"btnUsbSave\" class=\"btn btn-main\" onclick=\"saveUsbTrace()\">SAVE SNAPSHOT TO SD</button>"
    "</div>"
    "<div class=\"usb-grid\">"
    "<div class=\"usb-card\"><span class=\"label\">LOGGING</span><div id=\"usbTraceModeVal\" class=\"value\">-</div></div>"
    "<div class=\"usb-card\"><span class=\"label\">LINK STATE</span><div id=\"usbTraceLink\" class=\"value\">-</div></div>"
    "<div class=\"usb-card\"><span class=\"label\">HOST STATE</span><div id=\"usbTraceHost\" class=\"value\">-</div></div>"
    "<div class=\"usb-card\"><span class=\"label\">MEDIA STATE</span><div id=\"usbTraceMedia\" class=\"value\">-</div></div>"
    "<div class=\"usb-card\"><span class=\"label\">RAM LOG</span><div id=\"usbTraceBuffer\" class=\"value\">-</div></div>"
    "<div class=\"usb-card\"><span class=\"label\">EVENTS / LOST</span><div id=\"usbTraceCounts\" class=\"value\">-</div></div>"
    "<div class=\"usb-card\"><span class=\"label\">LAST ACTIVITY</span><div id=\"usbTraceLast\" class=\"value\">-</div></div>"
    "<div class=\"usb-card\"><span class=\"label\">READ / WRITE</span><div id=\"usbTraceRw\" class=\"value\">-</div></div>"
    "<div class=\"usb-card\"><span class=\"label\">LAST SAVED</span><div id=\"usbTraceSaved\" class=\"value\">-</div></div>"
    "</div>"
    "<table class=\"diag-table\">"
    "<tr><th>Metric</th><th>Value</th></tr>"
    "<tr><td>Session Duration</td><td id=\"usbTraceDuration\" class=\"val-num\">-</td></tr>"
    "<tr><td>First Activity</td><td id=\"usbTraceFirst\" class=\"val-num\">-</td></tr>"
    "<tr><td>Last READ10</td><td id=\"usbTraceLastRead\" class=\"val-num\">-</td></tr>"
    "<tr><td>Last WRITE10</td><td id=\"usbTraceLastWrite\" class=\"val-num\">-</td></tr>"
    "<tr><td>Last FLUSH</td><td id=\"usbTraceLastFlush\" class=\"val-num\">-</td></tr>"
    "<tr><td>Max Idle Gap</td><td id=\"usbTraceIdleGap\" class=\"val-num\">-</td></tr>"
    "<tr><td>Max Burst</td><td id=\"usbTraceBurst\" class=\"val-num\">-</td></tr>"
    "<tr><td>Other SCSI / Errors</td><td id=\"usbTraceOther\" class=\"val-num\">-</td></tr>"
    "</table><br>"
    "<div class=\"usb-events\"><table><thead><tr><th style=\"width:60px;\">SEQ</th><th style=\"width:90px;\">T</th><th style=\"width:140px;\">EVENT</th><th>DETAILS</th></tr></thead><tbody id=\"usbTraceBody\"></tbody></table></div>"
    "</div></div><script>"
    "let currentPath='/';let selected=null;let selectedQueue=null;let uploading=false;let downloading=false;let filled=false;"
    "let pc=null;let pb=null;let pt=null;"
    "let activeUploadXhr=null;let activeDownloadAbort=null;let activeDownloadXhr=null;"
    "let lastUsbMode=null;let sortKey='name';let sortDir=1;let currentTab='setup';"
    "let selectedWifiProfile=-1;"
    "let wifiProfilesCache=[];"
    "let wifiScanBusy=false;"
    "let usbTraceCfgDirty=false;"
    "function updateWifiProfileButtons(){document.getElementById('btnWifiUse').disabled=selectedWifiProfile<0;"
    "document.getElementById('btnWifiAuto').disabled=selectedWifiProfile<0;"
    "document.getElementById('btnWifiDel').disabled=selectedWifiProfile<0;}"
    "async function refreshWifiProfiles(){try{const r=await fetch('/api/wifi/profiles');if(!r.ok)return;const j=await r.json();"
    "const tb=document.getElementById('wifiProfilesBody');tb.innerHTML='';const items=j.items||[];wifiProfilesCache=items;"
    "if(items.findIndex(i=>i.index===selectedWifiProfile)<0)selectedWifiProfile=-1;"
    "if(!items.length){const tr=document.createElement('tr');tr.innerHTML='<td colspan=\"3\" style=\"color:rgba(0,243,255,0.55);\">NO SAVED NETWORKS</td>';tb.appendChild(tr);updateWifiProfileButtons();return;}"
    "items.forEach(i=>{const tr=document.createElement('tr');if(i.active)tr.classList.add('active');if(i.index===selectedWifiProfile)tr.classList.add('selected');"
    "tr.innerHTML='<td>'+(i.active?'ACTIVE':'SAVED')+'</td><td>'+(i.ssid||'')+'</td><td>'+(i.preferred_bssid||'AUTO')+'</td>';"
    "tr.onclick=()=>{selectedWifiProfile=(selectedWifiProfile===i.index?-1:i.index);refreshWifiProfiles();};tb.appendChild(tr);});updateWifiProfileButtons();}catch(e){console.error(e);}}"
    "async function useWifiProfile(){if(selectedWifiProfile<0)return;const msg=document.getElementById('saveMsg');msg.textContent='ACTIVATING PROFILE...';"
    "const r=await fetch('/api/wifi/profile/activate',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({index:selectedWifiProfile})});const j=await r.json();"
    "msg.textContent=j.ok?(j.reboot?'PROFILE ACTIVATED. REBOOTING...':'PROFILE ACTIVATED'):'ERROR: '+(j.error||'failed');if(j.ok){selectedWifiProfile=-1;filled=false;await updateStatus();await refreshWifiProfiles();}}"
    "async function clearWifiPin(){if(selectedWifiProfile<0)return;const msg=document.getElementById('saveMsg');msg.textContent='CLEARING AP LOCK...';"
    "const r=await fetch('/api/wifi/profile/pin',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({index:selectedWifiProfile,bssid:''})});const j=await r.json();"
    "msg.textContent=j.ok?'AP LOCK CLEARED':'ERROR: '+(j.error||'failed');if(j.ok){await refreshWifiProfiles();}}"
    "async function deleteWifiProfile(){if(selectedWifiProfile<0)return;if(!confirm('DELETE SELECTED WIFI PROFILE?'))return;const msg=document.getElementById('saveMsg');msg.textContent='DELETING PROFILE...';"
    "const r=await fetch('/api/wifi/profile/delete',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({index:selectedWifiProfile})});const j=await r.json();"
    "msg.textContent=j.ok?'PROFILE DELETED':'ERROR: '+(j.error||'failed');if(j.ok){selectedWifiProfile=-1;filled=false;await updateStatus();await refreshWifiProfiles();}}"
    "async function pinWifiAp(index,bssid){const msg=document.getElementById('saveMsg');msg.textContent='PINNING AP...';"
    "const r=await fetch('/api/wifi/profile/pin',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({index:index,bssid:bssid})});const j=await r.json();"
    "msg.textContent=j.ok?'AP PINNED':'ERROR: '+(j.error||'failed');if(j.ok){await refreshWifiProfiles();}}"
    "async function scanWifiNetworks(){if(wifiScanBusy)return;wifiScanBusy=true;const btn=document.getElementById('btnWifiScan');const msg=document.getElementById('wifiScanMsg');const tb=document.getElementById('wifiScanBody');const cards=document.getElementById('wifiScanCards');"
    "btn.disabled=true;msg.textContent='SCANNING...';tb.innerHTML='<tr><td colspan=\"6\" style=\"color:rgba(0,243,255,0.55);\">SCANNING...</td></tr>';cards.innerHTML='<div class=\"wifi-scan-card\" style=\"color:rgba(0,243,255,0.55);\">SCANNING...</div>';"
    "try{const r=await fetch('/api/wifi/scan',{method:'POST'});const j=await r.json();if(!j.ok){msg.textContent='SCAN ERROR: '+(j.error||'failed');tb.innerHTML='<tr><td colspan=\"6\" style=\"color:rgba(255,80,160,0.75);\">SCAN FAILED</td></tr>';cards.innerHTML='<div class=\"wifi-scan-card\" style=\"color:rgba(255,80,160,0.75);\">SCAN FAILED</div>';return;}"
    "const items=j.items||[];msg.textContent='FOUND '+items.length+' NETWORK'+(items.length===1?'':'S')+'.';tb.innerHTML='';"
    "cards.innerHTML='';if(!items.length){tb.innerHTML='<tr><td colspan=\"6\" style=\"color:rgba(0,243,255,0.55);\">NO NETWORKS FOUND</td></tr>';cards.innerHTML='<div class=\"wifi-scan-card\" style=\"color:rgba(0,243,255,0.55);\">NO NETWORKS FOUND</div>';return;}"
    "items.forEach(i=>{const tr=document.createElement('tr');const rssi=(i.rssi===undefined||i.rssi===null)?'':i.rssi;const apBtn=(i.profile_index>=0)?(i.preferred?'<button class=\"btn btn-main\" style=\"min-width:0;padding:4px 8px;\">PINNED</button>':'<button class=\"btn btn-main\" style=\"min-width:0;padding:4px 8px;\" onclick=\"pinWifiAp('+i.profile_index+',\\''+(i.bssid||'')+'\\')\">PIN AP</button>'):'<span style=\"color:rgba(0,243,255,0.4);\">SAVE FIRST</span>';tr.innerHTML='<td>'+(i.ssid||'<hidden>')+'</td><td>'+rssi+' dBm</td><td>'+(i.channel||'')+'</td><td>'+(i.auth||'')+'</td><td>'+(i.bssid||'')+'</td><td>'+apBtn+'</td>';tb.appendChild(tr);const card=document.createElement('div');card.className='wifi-scan-card';const cardBtn=(i.profile_index>=0)?(i.preferred?'<div style=\"color:var(--green);margin-top:8px;\">PINNED TO PROFILE</div>':'<button class=\"btn btn-main\" style=\"width:100%;margin-top:8px;\" onclick=\"pinWifiAp('+i.profile_index+',\\''+(i.bssid||'')+'\\')\">PIN THIS AP</button>'):'<div style=\"color:rgba(0,243,255,0.45);margin-top:8px;\">SAVE THIS SSID FIRST</div>';card.innerHTML='<div class=\"wifi-scan-top\"><div class=\"wifi-scan-ssid\">'+(i.ssid||'&lt;hidden&gt;')+'</div><div class=\"wifi-scan-rssi\">'+rssi+' dBm</div></div><div class=\"wifi-scan-meta\"><span>CH</span><span>'+(i.channel||'')+'</span><span>AUTH</span><span>'+(i.auth||'')+'</span><span>BSSID</span><span>'+(i.bssid||'')+'</span></div>'+cardBtn;cards.appendChild(card);});}"
    "catch(e){console.error(e);msg.textContent='SCAN ERROR';tb.innerHTML='<tr><td colspan=\"6\" style=\"color:rgba(255,80,160,0.75);\">SCAN FAILED</td></tr>';cards.innerHTML='<div class=\"wifi-scan-card\" style=\"color:rgba(255,80,160,0.75);\">SCAN FAILED</div>';}"
    "finally{wifiScanBusy=false;btn.disabled=false;}}"
    "function fmt(b){if(b<1024)return b+' B';if(b<1048576)return(b/1024).toFixed(1)+' KB';return(b/1048576).toFixed(1)+' MB';}"
    "function fmtSize(b){if(!b)return'';if(b<1048576)return (b/1024).toFixed(1)+' KB';return (b/1048576).toFixed(2)+' MB';}"
    "function fmtDate(ts){if(!ts)return'';const d=new Date(ts*1000);return d.toLocaleString().replace(',', '');}"
    "function fmtMs(ms){if(!ms&&ms!==0)return'-';if(ms<1000)return ms+' ms';if(ms<60000)return(ms/1000).toFixed(2)+' s';return Math.floor(ms/60000)+'m '+Math.floor((ms%60000)/1000)+'s';}"
    "function queueStateLabel(s){if(s.sync_in_progress)return'COPYING';if(s.has_pending)return'PENDING';if(s.backend_ready)return'EMPTY';return s.initialized?'IDLE':'INACTIVE';}"
    "function sortLabel(k){return sortKey===k?(sortDir>0?' ▲':' ▼'):'';}"
    "function updateSortHeaders(){document.getElementById('thName').textContent='NAME'+sortLabel('name');"
    "document.getElementById('thDate').textContent='DATE'+sortLabel('date');}"
    "function setSort(k){if(sortKey===k){sortDir*=-1;}else{sortKey=k;sortDir=1;}refreshFiles();}"
    "function sortItems(items){items.sort((a,b)=>{if(a.type!==b.type)return a.type==='dir'?-1:1;"
    "if(sortKey==='date'){const av=a.mtime||0;const bv=b.mtime||0;return (av-bv)*sortDir;}"
    "const an=(a.name||'').toLowerCase();const bn=(b.name||'').toLowerCase();"
    "if(an<bn)return -1*sortDir;if(an>bn)return 1*sortDir;return 0;});}"
    "function refreshStorageView(){refreshFiles();}"
    "function setTab(t){document.querySelectorAll('.view').forEach(e=>e.classList.remove('active'));"
    "document.querySelectorAll('.tab-btn').forEach(e=>e.classList.remove('active'));"
    "currentTab=t;"
    "document.getElementById(t+'View').classList.add('active');"
    "document.getElementById('tab'+(t==='setup'?'Setup':(t==='files'?'Files':'Usb'))).classList.add('active');"
    "if(t==='files') refreshStorageView();if(t==='usb') refreshUsbTrace();if(t==='setup') refreshWifiProfiles();}"
    "function initUsbTraceControls(){const mode=document.getElementById('usbTraceMode');const interval=document.getElementById('usbTraceInterval');"
    "const markDirty=()=>{usbTraceCfgDirty=true;};const clearDirty=()=>{usbTraceCfgDirty=false;};"
    "mode.addEventListener('change',markDirty);interval.addEventListener('input',markDirty);"
    "mode.addEventListener('blur',clearDirty);interval.addEventListener('blur',clearDirty);}"
    "function usbTraceDetail(e){let parts=[];if(e.type==='READ10'||e.type==='WRITE10'){parts.push('count='+(e.sample_count||1));"
    "parts.push('blocks='+(e.blocks||0));parts.push('lba='+(e.lba_first||0)+'..'+(e.lba_last||0));"
    "parts.push('span='+(e.lba_min||0)+'..'+(e.lba_max||0));if(e.max_blocks)parts.push('max_blocks='+e.max_blocks);}"
    "else if((e.sample_count||1)>1){parts.push('count='+e.sample_count);}"
    "if(e.bytes)parts.push('bytes='+fmt(e.bytes));if(e.offset)parts.push('offset='+e.offset);"
    "parts.push('opcode='+e.opcode_name+' (0x'+Number(e.opcode||0).toString(16).padStart(2,'0').toUpperCase()+')');"
    "parts.push('result='+e.result);if(e.error_code)parts.push('err='+e.error_code);return parts.join(' | ');}"
    "async function refreshUsbTrace(){try{const r=await fetch('/api/usb/trace');const j=await r.json();"
    "document.getElementById('usbTraceModeVal').textContent=(j.logging_mode||'OFF')+' @ '+fmtMs(j.compact_interval_ms||0);"
    "document.getElementById('usbTraceLink').textContent=j.link_state||'-';"
    "document.getElementById('usbTraceHost').textContent=j.host_state||'-';"
    "document.getElementById('usbTraceMedia').textContent=j.media_state||'-';"
    "document.getElementById('usbTraceBuffer').textContent=fmt(j.buffer_bytes||0)+' / '+(j.entry_capacity||0)+' entries';"
    "document.getElementById('usbTraceCounts').textContent=(j.entries_stored||0)+' / lost '+(j.lost_events||0);"
    "document.getElementById('usbTraceLast').textContent=fmtMs(j.last_activity_ms);"
    "document.getElementById('usbTraceRw').textContent='R '+(j.read10_count||0)+' / W '+(j.write10_count||0);"
    "document.getElementById('usbTraceSaved').textContent=j.last_saved_path||'-';"
    "document.getElementById('usbTraceDuration').textContent=fmtMs(j.session_duration_ms);"
    "document.getElementById('usbTraceFirst').textContent=fmtMs(j.first_activity_ms);"
    "document.getElementById('usbTraceLastRead').textContent=fmtMs(j.last_read_ms);"
    "document.getElementById('usbTraceLastWrite').textContent=fmtMs(j.last_write_ms);"
    "document.getElementById('usbTraceLastFlush').textContent=fmtMs(j.last_flush_ms);"
    "document.getElementById('usbTraceIdleGap').textContent=fmtMs(j.max_idle_gap_ms);"
    "document.getElementById('usbTraceBurst').textContent=(j.max_burst_events||0)+' events';"
    "document.getElementById('usbTraceOther').textContent=(j.other_scsi_count||0)+' / '+(j.error_count||0);"
    "document.getElementById('btnUsbSave').disabled=!j.can_save_snapshot;"
    "document.getElementById('btnUsbClear').disabled=!j.can_clear;"
    "if(!usbTraceCfgDirty){document.getElementById('usbTraceMode').value=j.logging_mode||'OFF';"
    "document.getElementById('usbTraceInterval').value=j.compact_interval_ms||500;}"
    "const body=document.getElementById('usbTraceBody');body.innerHTML='';(j.recent||[]).forEach(e=>{const tr=document.createElement('tr');"
    "const tLabel=e.duration_ms&&e.duration_ms>0?(fmtMs(e.t_ms)+'..'+fmtMs(e.t_ms+e.duration_ms)):fmtMs(e.t_ms);"
    "tr.innerHTML='<td>'+e.seq+'</td><td>'+tLabel+'</td><td>'+e.type+(e.compact?' *':'')+'</td><td>'+usbTraceDetail(e)+'</td>';body.appendChild(tr);});"
    "if(!(j.recent||[]).length){const tr=document.createElement('tr');tr.innerHTML='<td colspan=\"4\">NO EVENTS</td>';body.appendChild(tr);}"
    "}catch(e){console.error(e);}}"
    "async function clearUsbTrace(){await fetch('/api/usb/trace/clear',{method:'POST'});refreshUsbTrace();updateStatus();}"
    "async function saveUsbTrace(){const r=await fetch('/api/usb/trace/save',{method:'POST'});if(!r.ok){alert('Snapshot unavailable');return;}const j=await r.json();alert('Saved to '+(j.path||''));refreshUsbTrace();}"
    "async function applyUsbTraceConfig(){const msg=document.getElementById('usbTraceCfgMsg');"
    "const mode=document.getElementById('usbTraceMode').value;const interval=parseInt(document.getElementById('usbTraceInterval').value||'500',10);"
    "msg.textContent='APPLYING...';const r=await fetch('/api/usb/trace/config',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({mode:mode,interval_ms:interval})});"
    "if(!r.ok){msg.textContent='ERROR';return;}usbTraceCfgDirty=false;msg.textContent='SAVED';refreshUsbTrace();}"
    "async function updateStatus(){try{const r=await fetch('/api/status');const j=await r.json();"
    "const sSys=document.getElementById('stSys');const sUsb=document.getElementById('stUsb');"
    "if(j.sta_connected){sSys.textContent='ONLINE ('+j.sta_ip+')';sSys.className='status-badge status-ok';}"
    "else if(j.sta_connecting){sSys.textContent='CONNECTING...';sSys.className='status-badge status-warn';}"
    "else{sSys.textContent='OFFLINE (AP)';sSys.className='status-badge';}"
    "if(j.usb_mode==='ATTACHED'){sUsb.textContent='ATTACHED';sUsb.className='status-badge status-warn';"
    "document.getElementById('usbWarning').style.display='block';document.getElementById('btnMkdir').disabled=true;"
    "document.getElementById('btnAttach').style.display='none';document.getElementById('btnDetach').style.display='inline-block';}"
    "else{sUsb.textContent='DETACHED';sUsb.className='status-badge status-ok';"
    "document.getElementById('usbWarning').style.display='none';document.getElementById('btnMkdir').disabled=false;"
    "document.getElementById('btnAttach').style.display='inline-block';document.getElementById('btnDetach').style.display='none';}"
    "if(currentTab==='files'&&lastUsbMode&&lastUsbMode!==j.usb_mode){refreshStorageView();}"
    "if(currentTab==='usb'){refreshUsbTrace();}"
    "lastUsbMode=j.usb_mode;"
    "document.getElementById('valDevName').textContent=j.dev_name;"
    "document.getElementById('valSsid').textContent=j.ssid||j.ap_ssid;"
    "document.getElementById('valBssid').textContent=j.bssid||'-';"
    "document.getElementById('valIp').textContent=j.sta_ip;"
    "document.getElementById('valLastIp').textContent=j.last_sta_ip||'-';"
    "document.getElementById('valRssi').textContent=j.rssi+' dBm';"
    "document.getElementById('valUptime').textContent=Math.floor(j.uptime_s/60)+'m '+j.uptime_s%60+'s';"
    "document.getElementById('valSd').textContent=j.sd_mounted?'MOUNTED':'UNMOUNTED';"
    "if(!filled){document.getElementById('device_name').value=j.dev_name||'';document.getElementById('sta_ssid').value=j.ssid||'';"
    "document.getElementById('sta_psk').value=j.sta_psk||'';document.getElementById('web_port').value=j.web_port||8080;"
    "document.getElementById('server_url').value=j.server_url||'';"
    "document.getElementById('server_enabled').value=(j.server_enabled===false||j.server_enabled===0)?'0':'1';"
    "document.getElementById('poll_interval_sec').value=j.poll_interval_sec||5;"
    "document.getElementById('wifi_boot').value=(j.wifi_boot||'ap').toLowerCase();filled=true;}"
    "}catch(e){console.error(e);}}initUsbTraceControls();setInterval(updateStatus,2000);updateStatus();refreshWifiProfiles();"
    "document.getElementById('cfgForm').onsubmit=async(e)=>{e.preventDefault();const msg=document.getElementById('saveMsg');"
    "msg.textContent='SAVING...';const fd=new FormData(e.target);const r=await fetch('/api/config',{method:'POST',body:new URLSearchParams(fd)});"
    "const j=await r.json();msg.textContent=j.ok?(j.reboot?'SAVED. REBOOTING...':'SAVED. CONNECTING...'):'ERROR: '+j.error;if(j.ok){filled=false;refreshWifiProfiles();}};"
    "async function getQueueNamesByState(state){try{const r=await fetch('/api/queue/list');if(!r.ok)return[];const j=await r.json();return (j.items||[]).filter(i=>(i.state||'')===state).map(i=>i.name||'').filter(Boolean);}catch(e){console.error(e);return[];}}"
    "async function usbAction(act){let pendingDownloads=[];if(act==='detach'&&currentTab==='files'){pendingDownloads=await getQueueNamesByState('DOWNLOAD');}"
    "let j={ok:false};try{const r=await fetch('/api/usb/'+act,{method:'POST'});j=await r.json();}catch(e){console.error(e);}await updateStatus();"
    "if(currentTab==='files'){setTimeout(()=>refreshStorageView(),150);}if(act==='detach'&&j&&j.ok&&pendingDownloads.length){setTimeout(()=>processQueuedDownloads(pendingDownloads),260);}}"
    "async function refreshQueue(){try{const rs=await fetch('/api/queue/status');const rl=await fetch('/api/queue/list');"
    "if(!rs.ok||!rl.ok)return;const s=await rs.json();const l=await rl.json();"
    "document.getElementById('queueState').textContent=queueStateLabel(s);"
    "document.getElementById('queueFiles').textContent=(s.pending_count||0).toString();"
    "document.getElementById('queueBytes').textContent=fmt(s.pending_bytes||0);"
    "document.getElementById('queueBackend').textContent=s.backend_ready?'READY':'PLANNED';"
    "const tb=document.getElementById('queueBody');tb.innerHTML='';const items=l.items||[];selectedQueue=null;"
    "if(!items.length){const tr=document.createElement('tr');const td=document.createElement('td');td.colSpan=4;td.style.color='var(--muted)';td.textContent='QUEUE IS EMPTY';tr.appendChild(td);tb.appendChild(tr);updateFileButtons();return;}"
    "items.forEach(i=>{const tr=document.createElement('tr');const c1=document.createElement('td');const c2=document.createElement('td');const c3=document.createElement('td');const c4=document.createElement('td');"
    "c1.textContent=i.state||'PENDING';c2.textContent=i.name||'';c3.textContent=fmt(i.size_bytes||0);c4.textContent=fmtDate(i.mtime||0);"
    "tr.onclick=()=>{if(selectedQueue&&selectedQueue.name===i.name&&selectedQueue.state===(i.state||'PENDING')){tr.classList.remove('selected');selectedQueue=null;}else{Array.from(tb.children).forEach(r=>r.classList.remove('selected'));"
    "Array.from(document.getElementById('fsBody').children).forEach(r=>r.classList.remove('selected'));selected=null;tr.classList.add('selected');selectedQueue={name:i.name,state:(i.state||'PENDING')};}updateFileButtons();};"
    "tr.appendChild(c1);tr.appendChild(c2);tr.appendChild(c3);tr.appendChild(c4);tb.appendChild(tr);});updateFileButtons();"
    "}catch(e){console.error(e);}}"
    "function baseName(p){const parts=(p||'').split('/');return parts[parts.length-1]||'download.bin';}"
    "async function downloadToPc(url,fname){downloading=true;pc=document.getElementById('progressContainer');pb=document.getElementById('progressBar');pt=document.getElementById('progressText');"
    "pc.style.display='flex';const done=()=>{downloading=false;activeDownloadAbort=null;activeDownloadXhr=null;resetTransferUi();};"
    "try{if(window.showSaveFilePicker){const handle=await window.showSaveFilePicker({suggestedName:fname});"
    "const writable=await handle.createWritable();const ctrl=new AbortController();activeDownloadAbort=ctrl;const res=await fetch(url,{signal:ctrl.signal});"
    "if(!res.ok){let msg='Download failed';try{const j=await res.json();if(j.error)msg=j.error;}catch(e){}await writable.abort();alert(msg);done();return false;}"
    "const total=parseInt(res.headers.get('X-Content-Length')||res.headers.get('Content-Length')||'0',10);const reader=res.body.getReader();const start=performance.now();let received=0;"
    "while(true){const {done:rdDone,value}=await reader.read();if(rdDone)break;received+=value.length;await writable.write(value);progressUpdate(received,total,start,'DOWNLOADING');}"
    "await writable.close();done();return true;}else{return await new Promise(resolve=>{const xhr=new XMLHttpRequest();activeDownloadXhr=xhr;const start=performance.now();xhr.responseType='blob';"
    "xhr.onprogress=e=>{let total=e.total;const h=xhr.getResponseHeader('X-Content-Length');if(!total&&h)total=parseInt(h,10);progressUpdate(e.loaded,total||0,start,'DOWNLOADING');};"
    "xhr.onload=()=>{if(xhr.status===200){const a=document.createElement('a');a.href=URL.createObjectURL(xhr.response);a.download=fname;document.body.appendChild(a);a.click();"
    "setTimeout(()=>{URL.revokeObjectURL(a.href);a.remove();},1000);done();resolve(true);}else{alert('Download failed');done();resolve(false);}};"
    "xhr.onerror=()=>{alert('Download failed');done();resolve(false);};xhr.onabort=()=>{done();resolve(false);};xhr.open('GET',url);xhr.send();});}}catch(e){alert('Download failed');done();return false;}}"
    "async function removeQueueItem(path,state){await fetch('/api/queue/delete',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({path:path,state:state})});}"
    "async function processQueuedDownloads(paths){for(const name of (paths||[])){const ok=await downloadToPc('/api/queue/download?path='+encodeURIComponent('/'+name),baseName(name));"
    "if(ok){try{await removeQueueItem(name,'READY');}catch(e){console.error(e);}}else{break;}}refreshQueue();}"
    "async function refreshFiles(){const r=await fetch('/api/fs/list?path='+encodeURIComponent(currentPath));"
    "const j=await r.json();currentPath=j.path||'/';document.getElementById('fsPath').textContent=currentPath;"
    "const tb=document.getElementById('fsBody');tb.innerHTML='';selected=null;selectedQueue=null;updateFileButtons();"
    "const items=(j.items||[]).slice();sortItems(items);updateSortHeaders();"
    "if(currentPath!=='/'){addRow({type:'dir',name:'..',mtime:0});}"
    "items.forEach(i=>addRow(i));refreshQueue();}"
    "function updateFileButtons(){const s=!!selected;const p=(selected&&selected.type==='dir'&&selected.name==='..');"
    "const directFileEn=s&&!p&&selected.type==='file';const downEn=(!!selectedQueue&&selectedQueue.state==='READY')||directFileEn;const renEn=directFileEn&&lastUsbMode!=='ATTACHED';const delEn=!!selectedQueue||(s&&!p);"
    "document.getElementById('btnDown').disabled=!downEn;"
    "document.getElementById('btnRen').disabled=!renEn;"
    "document.getElementById('btnDel').disabled=!delEn;}"
    "function addRow(i){const tr=document.createElement('tr');"
    "const dateStr=fmtDate(i.mtime);"
    "const sizeStr=i.type==='file'?fmtSize(i.size||0):'';"
    "if(i.recent){tr.classList.add('recent-sync');}"
    "tr.innerHTML='<td>'+(i.type==='dir'?'[DIR]':'[FILE]')+'</td><td>'+i.name+'</td><td>'+sizeStr+'</td><td>'+dateStr+'</td>';"
    /* TOGGLE LOGIC */
    "tr.onclick=()=>{if(selected===i){tr.classList.remove('selected');selected=null;}else{"
    "Array.from(tr.parentNode.children).forEach(r=>r.classList.remove('selected'));Array.from(document.getElementById('queueBody').children).forEach(r=>r.classList.remove('selected'));selectedQueue=null;tr.classList.add('selected');selected=i;}"
    "updateFileButtons();};"
    "tr.ondblclick=()=>{if(i.type==='dir'){currentPath=i.name==='..'?currentPath.split('/').slice(0,-1).join('/')||'/':(currentPath==='/'?'/':currentPath+'/')+i.name;refreshFiles();}};"
    "document.getElementById('fsBody').appendChild(tr);}"
    "function triggerUpload(){document.getElementById('fileInput').click();}"
    "document.getElementById('fileInput').onchange=(e)=>{if(e.target.files[0]) uploadFile(e.target.files[0]);};"
    "const dz=document.getElementById('dropZone');"
    "dz.ondragover=e=>{e.preventDefault();dz.classList.add('hover');};dz.ondragleave=()=>{dz.classList.remove('hover');};"
    "dz.ondrop=e=>{e.preventDefault();dz.classList.remove('hover');if(e.dataTransfer.files[0]) uploadFile(e.dataTransfer.files[0]);};"
    "function uploadFile(file){if(uploading||downloading)return;uploading=true;"
    "pc=document.getElementById('progressContainer');pb=document.getElementById('progressBar');pt=document.getElementById('progressText');"
    "pc.style.display='flex';uploadRaw(file,true);}"
    "function progressUpdate(loaded,total,start,label){const t=(performance.now()-start)/1000;const s=t>0?loaded/t:0;"
    "if(total>0){const p=(loaded/total)*100;pb.style.width=p+'%';pt.textContent=label+': '+p.toFixed(0)+'% @ '+fmt(s)+'/s';}"
    "else{pb.style.width='100%';pt.textContent=label+': '+fmt(loaded)+' @ '+fmt(s)+'/s';}}"
    "function resetTransferUi(){if(pb){pb.style.width='0%';}if(pt){pt.textContent='';}"
    "if(pc){pc.style.display='none';}}"
    "function uploadErrorMessage(xhr){let msg='Upload failed';"
    "if(xhr&&xhr.responseText){try{const j=JSON.parse(xhr.responseText);if(j&&j.error)msg='Upload failed: '+j.error;}catch(e){}}"
    "if(xhr&&xhr.status&&msg==='Upload failed')msg='Upload failed ('+xhr.status+')';return msg;}"
    "function shouldFallbackUpload(xhr){return !!(xhr&&(xhr.status===404||xhr.status===405||xhr.status===415||xhr.status===501));}"
    "function uploadRaw(file,allowFallback){const xhr=new XMLHttpRequest();activeUploadXhr=xhr;const start=performance.now();"
    "xhr.upload.onprogress=e=>{progressUpdate(e.loaded,e.total,start,'UPLOADING');};"
    "xhr.onload=()=>{activeUploadXhr=null;if(xhr.status===200){uploading=false;resetTransferUi();refreshStorageView();}"
    "else if(allowFallback&&shouldFallbackUpload(xhr)){uploadMultipart(file);}else{uploading=false;alert(uploadErrorMessage(xhr));resetTransferUi();}};"
    "xhr.onerror=()=>{activeUploadXhr=null;uploading=false;alert('Upload failed: network error');resetTransferUi();};"
    "xhr.onabort=()=>{activeUploadXhr=null;uploading=false;resetTransferUi();};"
    "const mtime=(file.lastModified||Date.now());"
    "const url='/api/fs/upload_raw?path='+encodeURIComponent(currentPath)+'&name='+encodeURIComponent(file.name)"
    "+'&overwrite=1&mtime='+encodeURIComponent(mtime);"
    "xhr.open('POST',url);xhr.setRequestHeader('Content-Type','application/octet-stream');xhr.send(file);}"
    "function uploadMultipart(file){const fd=new FormData();fd.append('file',file);const xhr=new XMLHttpRequest();activeUploadXhr=xhr;"
    "const start=performance.now();xhr.upload.onprogress=e=>{progressUpdate(e.loaded,e.total,start,'UPLOADING');};"
    "xhr.onload=()=>{activeUploadXhr=null;uploading=false;if(xhr.status===200){resetTransferUi();refreshStorageView();}else{alert(uploadErrorMessage(xhr));resetTransferUi();}};"
    "xhr.onerror=()=>{activeUploadXhr=null;uploading=false;alert('Upload failed: network error');resetTransferUi();};"
    "xhr.onabort=()=>{activeUploadXhr=null;uploading=false;resetTransferUi();};"
    "const mtime=(file.lastModified||Date.now());"
    "xhr.open('POST','/api/fs/upload?path='+encodeURIComponent(currentPath)"
    "+'&overwrite=1&mtime='+encodeURIComponent(mtime));xhr.send(fd);}"
    "async function fsDownload(){"
    "if(downloading||uploading)return;"
    "if(selectedQueue&&selectedQueue.state==='READY'){const ok=await downloadToPc('/api/queue/download?path='+encodeURIComponent('/'+selectedQueue.name),baseName(selectedQueue.name));"
    "if(ok){await removeQueueItem(selectedQueue.name,'READY');selectedQueue=null;refreshQueue();updateFileButtons();}return;}"
    "if(!selected||selected.type!=='file')return;"
    "const path=(currentPath==='/'?'/':currentPath+'/')+selected.name;"
    "if(lastUsbMode==='ATTACHED'){const r=await fetch('/api/queue/download',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({path:path})});"
    "if(!r.ok){alert('Queue download failed');return;}refreshQueue();return;}"
    "await downloadToPc('/api/fs/download?path='+encodeURIComponent(path),selected.name);}"
    "function cancelTransfer(){"
    "if(uploading&&activeUploadXhr){activeUploadXhr.abort();}"
    "if(downloading){if(activeDownloadAbort){activeDownloadAbort.abort();}if(activeDownloadXhr){activeDownloadXhr.abort();}}"
    "uploading=false;downloading=false;resetTransferUi();"
    "}"
    "async function fsMkdir(){const n=prompt('FOLDER NAME:');if(n) await apiCall('/api/fs/mkdir',{path:currentPath,name:n});}"
    "async function fsRename(){if(!selected)return;const n=prompt('NEW NAME:',selected.name);"
    "if(n) await apiCall('/api/fs/rename',{path:(currentPath==='/'?'/':currentPath+'/')+selected.name,new_name:n});}"
    "async function fsDelete(){if(selectedQueue){if(!confirm('DELETE QUEUED ITEM '+selectedQueue.name+'?'))return;"
    "await fetch('/api/queue/delete',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({path:selectedQueue.name,state:selectedQueue.state})});selectedQueue=null;refreshQueue();updateFileButtons();return;}"
    "if(!selected||!confirm('DELETE '+selected.name+'?'))return;"
    "await apiCall('/api/fs/delete',{path:(currentPath==='/'?'/':currentPath+'/')+selected.name});}"
    "async function apiCall(u,d){await fetch(u,{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(d)});refreshStorageView();}"
    "</script></body></html>";

static esp_err_t http_root_get(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_send(req, k_index_html, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t http_status_get(httpd_req_t *req)
{
    char resp[1536];
    uint32_t uptime_s = (uint32_t)(esp_timer_get_time() / 1000000ULL);
    bool mounted = sdcard_is_mounted();
    usb_trace_snapshot_t usb_trace;
    usb_trace_snapshot(&usb_trace);

    char last_ip[CONFIG_LAST_IP_LEN];
    char ssid[CONFIG_STA_SSID_LEN];
    char psk[CONFIG_STA_PSK_LEN];
    char dev_name[CONFIG_DEV_NAME_LEN];
    char server_url[CONFIG_SERVER_URL_LEN];
    uint16_t web_port = 8080;
    int poll_interval_sec = CONFIG_POLL_INTERVAL_DEFAULT;
    bool server_enabled = true;
    uint8_t boot_mode = WIFI_BOOT_AP;
    cfg_lock();
    json_sanitize(last_ip, sizeof(last_ip), s_cfg.last_sta_ip);
    json_sanitize(ssid, sizeof(ssid), s_cfg.sta_ssid);
    json_sanitize(psk, sizeof(psk), s_cfg.sta_psk);
    json_sanitize(dev_name, sizeof(dev_name), s_cfg.dev_name);
    json_sanitize(server_url, sizeof(server_url), s_cfg.server_url);
    web_port = s_cfg.web_port ? s_cfg.web_port : 8080;
    poll_interval_sec = s_cfg.poll_interval_sec > 0 ? s_cfg.poll_interval_sec : CONFIG_POLL_INTERVAL_DEFAULT;
    server_enabled = s_cfg.server_enabled != 0;
    boot_mode = s_cfg.wifi_boot_mode;
    cfg_unlock();

    char sta_ip[16];
    char sta_error[32];
    char bssid[18] = "";
    char mdns_name[32];
    bool sta_conn = false;
    bool sta_connecting = false;
    int rssi = 0;
    state_lock();
    strncpy(sta_ip, s_sta_ip, sizeof(sta_ip));
    sta_ip[sizeof(sta_ip) - 1] = '\0';
    strncpy(sta_error, s_sta_error, sizeof(sta_error));
    sta_error[sizeof(sta_error) - 1] = '\0';
    strncpy(mdns_name, s_mdns_name, sizeof(mdns_name));
    mdns_name[sizeof(mdns_name) - 1] = '\0';
    sta_conn = s_sta_connected;
    sta_connecting = s_sta_connecting;
    rssi = s_sta_rssi;
    state_unlock();

    if (sta_conn)
    {
        wifi_ap_record_t ap_info;
        if (esp_wifi_sta_get_ap_info(&ap_info) == ESP_OK)
        {
            rssi = ap_info.rssi;
            format_bssid_string(bssid, sizeof(bssid), ap_info.bssid);
        }
    }

    const char *mode = s_active ? "SETUP" : "NORMAL";
    const char *boot_str = (boot_mode == WIFI_BOOT_STA) ? "STA" : "AP";
    const char *usb_host = msc_is_host_connected() ? "connected" : "disconnected";
    snprintf(resp, sizeof(resp),
             "{\"mode\":\"%s\",\"ap_ssid\":\"%s\",\"ap_ip\":\"%s\","
             "\"uptime_s\":%u,\"last_sta_ip\":\"%s\",\"usb_mode\":\"%s\",\"usb_host\":\"%s\","
             "\"sd_mounted\":%s,\"sta_connected\":%s,\"sta_connecting\":%s,"
             "\"sta_ip\":\"%s\",\"sta_error\":\"%s\",\"ssid\":\"%s\",\"bssid\":\"%s\",\"sta_psk\":\"%s\","
             "\"rssi\":%d,\"dev_name\":\"%s\",\"mdns_name\":\"%s\",\"web_port\":%u,"
             "\"server_url\":\"%s\",\"server_enabled\":%s,\"poll_interval_sec\":%d,\"wifi_boot\":\"%s\","
             "\"usb_trace_entries\":%u,\"usb_trace_lost\":%u,\"usb_trace_host_connected\":%s,"
             "\"usb_trace_host_idle\":%s,\"usb_trace_media_active\":%s}",
             mode,
             s_active ? s_ap_ssid : "",
             s_active ? s_ap_ip : "",
             (unsigned)uptime_s,
             last_ip[0] ? last_ip : "", // Передаем last_sta_ip
             usb_mode_str(),
             usb_host,
             mounted ? "true" : "false",
             sta_conn ? "true" : "false",
             sta_connecting ? "true" : "false",
             sta_ip,
             sta_error,
             ssid,
             bssid,
             psk,
             rssi,
             dev_name,
             mdns_name,
             (unsigned)web_port,
             server_url,
             server_enabled ? "true" : "false",
             poll_interval_sec,
             boot_str,
             (unsigned)usb_trace.entries_stored,
             (unsigned)usb_trace.lost_events,
             usb_trace.host_connected ? "true" : "false",
             usb_trace.host_idle ? "true" : "false",
             usb_trace.media_active ? "true" : "false");

    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t http_config_post(httpd_req_t *req)
{
    int total = req->content_len;
    if (total <= 0 || total > 1536)
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid size");
        return ESP_FAIL;
    }

    char body[1536];
    int received = 0;
    while (received < total)
    {
        int r = httpd_req_recv(req, body + received, total - received);
        if (r <= 0)
        {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "no body");
            return ESP_FAIL;
        }
        received += r;
    }
    body[received] = '\0';

    char err[32] = {0};
    bool ok = apply_config_form(body, err, sizeof(err));
    bool has_ssid = false;
    bool reboot_required = false;
    uint8_t boot_mode = WIFI_BOOT_AP;
    cfg_lock();
    has_ssid = (s_cfg.sta_ssid[0] != '\0');
    boot_mode = s_cfg.wifi_boot_mode;
    cfg_unlock();
    httpd_resp_set_type(req, "application/json");
    if (ok)
    {
        reboot_required = has_ssid && (boot_mode == WIFI_BOOT_STA);
        httpd_resp_send(req,
                        reboot_required ? "{\"ok\":true,\"reboot\":true}" : "{\"ok\":true,\"reboot\":false}",
                        HTTPD_RESP_USE_STRLEN);
    }
    else
    {
        char resp[64];
        snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"%s\"}", err[0] ? err : "failed");
        httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
    }
    if (ok && reboot_required)
    {
        schedule_reboot_ms(500);
    }
    else if (ok && has_ssid && boot_mode == WIFI_BOOT_STA)
    {
        schedule_sta_connect();
    }
    return ESP_OK;
}

static int find_profile_index_by_ssid(const wimill_config_t *cfg, const char *ssid)
{
    if (!cfg || !ssid || ssid[0] == '\0')
        return -1;
    for (int i = 0; i < CONFIG_WIFI_PROFILE_MAX; ++i)
    {
        const wifi_profile_t *profile = &cfg->wifi_profiles[i];
        if (!profile->valid || profile->ssid[0] == '\0')
            continue;
        if (strcmp(profile->ssid, ssid) == 0)
            return i;
    }
    return -1;
}

static esp_err_t http_wifi_profiles_get(httpd_req_t *req)
{
    char line[256];
    int i;
    bool first = true;
    wimill_config_t cfg_snapshot;
    httpd_resp_set_type(req, "application/json");
    httpd_resp_sendstr_chunk(req, "{\"active\":");
    cfg_lock();
    cfg_snapshot = s_cfg;
    cfg_unlock();
    snprintf(line, sizeof(line), "%d", cfg_snapshot.wifi_profile_active < CONFIG_WIFI_PROFILE_MAX ? (int)cfg_snapshot.wifi_profile_active : -1);
    httpd_resp_sendstr_chunk(req, line);
    httpd_resp_sendstr_chunk(req, ",\"count\":");
    snprintf(line, sizeof(line), "%d", config_wifi_profile_count(&cfg_snapshot));
    httpd_resp_sendstr_chunk(req, line);
    httpd_resp_sendstr_chunk(req, ",\"items\":[");
    for (i = 0; i < CONFIG_WIFI_PROFILE_MAX; ++i)
    {
        char safe_ssid[CONFIG_STA_SSID_LEN * 2];
        char preferred_bssid[18];
        const wifi_profile_t *profile = &cfg_snapshot.wifi_profiles[i];
        if (!profile->valid || profile->ssid[0] == '\0')
        {
            continue;
        }
        json_sanitize(safe_ssid, sizeof(safe_ssid), profile->ssid);
        if (safe_ssid[0] == '\0')
        {
            continue;
        }
        if (!first)
        {
            httpd_resp_sendstr_chunk(req, ",");
        }
        first = false;
        format_bssid_string(preferred_bssid, sizeof(preferred_bssid), profile->preferred_bssid);
        snprintf(line, sizeof(line),
                 "{\"index\":%d,\"ssid\":\"%s\",\"active\":%s,\"preferred_bssid\":\"%s\"}",
                 i, safe_ssid, (cfg_snapshot.wifi_profile_active == i) ? "true" : "false",
                 profile->has_preferred_bssid ? preferred_bssid : "");
        httpd_resp_sendstr_chunk(req, line);
    }
    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);
    return ESP_OK;
}

static esp_err_t http_wifi_profile_save(httpd_req_t *req)
{
    char body[320];
    char ssid[CONFIG_STA_SSID_LEN];
    char psk[CONFIG_STA_PSK_LEN];
    wimill_config_t next;
    esp_err_t err;

    if (!read_json_body(req, body, sizeof(body)))
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid body");
        return ESP_FAIL;
    }
    if (!json_get_string_value(body, "ssid", ssid, sizeof(ssid)) || ssid[0] == '\0')
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "ssid required");
        return ESP_FAIL;
    }
    if (!json_get_string_value(body, "psk", psk, sizeof(psk)))
    {
        psk[0] = '\0';
    }

    cfg_lock();
    next = s_cfg;
    cfg_unlock();
    err = config_wifi_profile_upsert(&next, ssid, psk, NULL);
    if (err != ESP_OK)
    {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"profile_limit\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    err = config_save(&next);
    if (err != ESP_OK)
    {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"save_failed\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    cfg_lock();
    s_cfg = next;
    cfg_unlock();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    if (next.wifi_boot_mode == WIFI_BOOT_STA && next.sta_ssid[0] != '\0')
    {
        schedule_sta_connect();
    }
    return ESP_OK;
}

static esp_err_t http_wifi_profile_activate(httpd_req_t *req)
{
    char body[128];
    int index = -1;
    wimill_config_t next;
    esp_err_t err;
    bool reboot_required = false;

    if (!read_json_body(req, body, sizeof(body)) || !json_get_int_value(body, "index", &index))
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid body");
        return ESP_FAIL;
    }

    cfg_lock();
    next = s_cfg;
    cfg_unlock();
    err = config_wifi_profile_activate(&next, (uint8_t)index);
    if (err != ESP_OK)
    {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"invalid_profile\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    err = config_save(&next);
    if (err != ESP_OK)
    {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"save_failed\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    cfg_lock();
    s_cfg = next;
    cfg_unlock();
    httpd_resp_set_type(req, "application/json");
    reboot_required = (next.wifi_boot_mode == WIFI_BOOT_STA && next.sta_ssid[0] != '\0');
    httpd_resp_send(req,
                    reboot_required ? "{\"ok\":true,\"reboot\":true}" : "{\"ok\":true,\"reboot\":false}",
                    HTTPD_RESP_USE_STRLEN);
    if (next.wifi_boot_mode == WIFI_BOOT_STA && next.sta_ssid[0] != '\0')
    {
        if (reboot_required)
            schedule_reboot_ms(500);
        else
            schedule_sta_connect();
    }
    return ESP_OK;
}

static esp_err_t http_wifi_profile_delete(httpd_req_t *req)
{
    char body[128];
    int index = -1;
    wimill_config_t next;
    esp_err_t err;

    if (!read_json_body(req, body, sizeof(body)) || !json_get_int_value(body, "index", &index))
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid body");
        return ESP_FAIL;
    }

    cfg_lock();
    next = s_cfg;
    cfg_unlock();
    err = config_wifi_profile_delete(&next, (uint8_t)index);
    if (err != ESP_OK)
    {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"invalid_profile\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    err = config_save(&next);
    if (err != ESP_OK)
    {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"save_failed\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    cfg_lock();
    s_cfg = next;
    cfg_unlock();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    if (next.wifi_boot_mode == WIFI_BOOT_STA && next.sta_ssid[0] != '\0')
    {
        schedule_sta_connect();
    }
    return ESP_OK;
}

static esp_err_t http_wifi_profile_pin_post(httpd_req_t *req)
{
    char body[160];
    char bssid_str[24];
    int index = -1;
    uint8_t bssid[6];
    bool enable = false;
    wimill_config_t next;
    esp_err_t err;

    if (!read_json_body(req, body, sizeof(body)) || !json_get_int_value(body, "index", &index))
    {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid body");
        return ESP_FAIL;
    }

    if (json_get_string_value(body, "bssid", bssid_str, sizeof(bssid_str)) && bssid_str[0] != '\0')
    {
        if (!parse_bssid_string(bssid_str, bssid))
        {
            httpd_resp_set_type(req, "application/json");
            httpd_resp_send(req, "{\"ok\":false,\"error\":\"invalid_bssid\"}", HTTPD_RESP_USE_STRLEN);
            return ESP_OK;
        }
        enable = true;
    }

    cfg_lock();
    next = s_cfg;
    cfg_unlock();
    err = config_wifi_profile_set_bssid(&next, (uint8_t)index, bssid, enable);
    if (err != ESP_OK)
    {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"invalid_profile\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    err = config_save(&next);
    if (err != ESP_OK)
    {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"save_failed\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }
    cfg_lock();
    s_cfg = next;
    cfg_unlock();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t http_wifi_scan_post(httpd_req_t *req)
{
    enum
    {
        WIFI_SCAN_LIMIT = 24
    };
    wifi_ap_record_t records[WIFI_SCAN_LIMIT];
    uint16_t count = WIFI_SCAN_LIMIT;
    esp_err_t err;
    bool busy = false;
    wimill_config_t cfg_snapshot;

    state_lock();
    busy = s_wifi_scan_running;
    if (!busy)
    {
        s_wifi_scan_running = true;
    }
    state_unlock();

    if (busy)
    {
        httpd_resp_set_type(req, "application/json");
        httpd_resp_send(req, "{\"ok\":false,\"error\":\"scan_busy\"}", HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    memset(records, 0, sizeof(records));
    httpd_resp_set_type(req, "application/json");
    cfg_lock();
    cfg_snapshot = s_cfg;
    cfg_unlock();

    err = ensure_wifi_scan_mode();
    if (err != ESP_OK)
    {
        state_lock();
        s_wifi_scan_running = false;
        state_unlock();
        char resp[96];
        snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"scan_mode\",\"code\":\"%s\"}", esp_err_to_name(err));
        httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    led_status_set_wifi_scan(true);
    err = esp_wifi_scan_start(NULL, true);
    if (err != ESP_OK)
    {
        led_status_set_wifi_scan(false);
        state_lock();
        s_wifi_scan_running = false;
        state_unlock();
        char resp[96];
        snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"scan_start\",\"code\":\"%s\"}", esp_err_to_name(err));
        httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    err = esp_wifi_scan_get_ap_records(&count, records);
    led_status_set_wifi_scan(false);
    if (err != ESP_OK)
    {
        state_lock();
        s_wifi_scan_running = false;
        state_unlock();
        char resp[96];
        snprintf(resp, sizeof(resp), "{\"ok\":false,\"error\":\"scan_read\",\"code\":\"%s\"}", esp_err_to_name(err));
        httpd_resp_send(req, resp, HTTPD_RESP_USE_STRLEN);
        return ESP_OK;
    }

    httpd_resp_sendstr_chunk(req, "{\"ok\":true,\"count\":");
    char line[320];
    snprintf(line, sizeof(line), "%u", (unsigned)count);
    httpd_resp_sendstr_chunk(req, line);
    httpd_resp_sendstr_chunk(req, ",\"items\":[");
    for (uint16_t i = 0; i < count; ++i)
    {
        char ssid[CONFIG_STA_SSID_LEN * 2];
        char bssid[18];
        int profile_index = -1;
        bool preferred = false;
        const wifi_ap_record_t *rec = &records[i];
        json_sanitize(ssid, sizeof(ssid), (const char *)rec->ssid);
        snprintf(bssid, sizeof(bssid), "%02X:%02X:%02X:%02X:%02X:%02X",
                 rec->bssid[0], rec->bssid[1], rec->bssid[2],
                 rec->bssid[3], rec->bssid[4], rec->bssid[5]);
        profile_index = find_profile_index_by_ssid(&cfg_snapshot, (const char *)rec->ssid);
        if (profile_index >= 0 && cfg_snapshot.wifi_profiles[profile_index].has_preferred_bssid &&
            memcmp(cfg_snapshot.wifi_profiles[profile_index].preferred_bssid, rec->bssid, 6) == 0)
        {
            preferred = true;
        }
        if (i > 0)
        {
            httpd_resp_sendstr_chunk(req, ",");
        }
        snprintf(line, sizeof(line),
                 "{\"ssid\":\"%s\",\"rssi\":%d,\"channel\":%u,\"auth\":\"%s\",\"bssid\":\"%s\",\"profile_index\":%d,\"preferred\":%s}",
                 ssid, (int)rec->rssi, (unsigned)rec->primary, wifi_auth_mode_name(rec->authmode), bssid,
                 profile_index, preferred ? "true" : "false");
        httpd_resp_sendstr_chunk(req, line);
    }
    httpd_resp_sendstr_chunk(req, "]}");
    httpd_resp_sendstr_chunk(req, NULL);

    state_lock();
    s_wifi_scan_running = false;
    state_unlock();
    return ESP_OK;
}

static esp_err_t setup_http_start(void)
{
    if (s_http)
    {
        return ESP_OK;
    }

    cfg_lock();
    uint16_t port = s_cfg.web_port ? s_cfg.web_port : 8080;
    cfg_unlock();

    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = port;
    cfg.max_uri_handlers = 32;
    cfg.stack_size = 16384;
    ESP_LOGI(TAG, "HTTPD stack_size=%u uri_handlers=%u", cfg.stack_size, cfg.max_uri_handlers);

    esp_err_t err = httpd_start(&s_http, &cfg);
    if (err != ESP_OK)
    {
        return err;
    }
    s_http_port = port;

    httpd_uri_t root = {
        .uri = "/",
        .method = HTTP_GET,
        .handler = http_root_get,
        .user_ctx = NULL,
    };
    httpd_uri_t status = {
        .uri = "/api/status",
        .method = HTTP_GET,
        .handler = http_status_get,
        .user_ctx = NULL,
    };
    httpd_uri_t config = {
        .uri = "/api/config",
        .method = HTTP_POST,
        .handler = http_config_post,
        .user_ctx = NULL,
    };
    httpd_uri_t wifi_profiles = {
        .uri = "/api/wifi/profiles",
        .method = HTTP_GET,
        .handler = http_wifi_profiles_get,
        .user_ctx = NULL,
    };
    httpd_uri_t wifi_profile_save = {
        .uri = "/api/wifi/profile/save",
        .method = HTTP_POST,
        .handler = http_wifi_profile_save,
        .user_ctx = NULL,
    };
    httpd_uri_t wifi_profile_activate = {
        .uri = "/api/wifi/profile/activate",
        .method = HTTP_POST,
        .handler = http_wifi_profile_activate,
        .user_ctx = NULL,
    };
    httpd_uri_t wifi_profile_delete = {
        .uri = "/api/wifi/profile/delete",
        .method = HTTP_POST,
        .handler = http_wifi_profile_delete,
        .user_ctx = NULL,
    };
    httpd_uri_t wifi_profile_pin = {
        .uri = "/api/wifi/profile/pin",
        .method = HTTP_POST,
        .handler = http_wifi_profile_pin_post,
        .user_ctx = NULL,
    };
    httpd_uri_t wifi_scan = {
        .uri = "/api/wifi/scan",
        .method = HTTP_POST,
        .handler = http_wifi_scan_post,
        .user_ctx = NULL,
    };

    err = register_setup_uri_checked(s_http, &root);
    if (err != ESP_OK)
    {
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }
    err = register_setup_uri_checked(s_http, &status);
    if (err != ESP_OK)
    {
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }
    err = register_setup_uri_checked(s_http, &config);
    if (err != ESP_OK)
    {
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }
    err = register_setup_uri_checked(s_http, &wifi_profiles);
    if (err != ESP_OK)
    {
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }
    err = register_setup_uri_checked(s_http, &wifi_profile_save);
    if (err != ESP_OK)
    {
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }
    err = register_setup_uri_checked(s_http, &wifi_profile_activate);
    if (err != ESP_OK)
    {
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }
    err = register_setup_uri_checked(s_http, &wifi_profile_delete);
    if (err != ESP_OK)
    {
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }
    err = register_setup_uri_checked(s_http, &wifi_profile_pin);
    if (err != ESP_OK)
    {
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }
    err = register_setup_uri_checked(s_http, &wifi_scan);
    if (err != ESP_OK)
    {
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }
    err = web_fs_register_handlers(s_http);
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "web fs handler registration failed: %s", esp_err_to_name(err));
        httpd_stop(s_http);
        s_http = NULL;
        return err;
    }

    return ESP_OK;
}

esp_err_t setup_mode_init(void)
{
    if (!s_cfg_mutex)
    {
        s_cfg_mutex = xSemaphoreCreateMutex();
        if (!s_cfg_mutex)
            return ESP_ERR_NO_MEM;
    }
    if (!s_state_mutex)
    {
        s_state_mutex = xSemaphoreCreateMutex();
        if (!s_state_mutex)
            return ESP_ERR_NO_MEM;
    }

    wimill_config_t cfg;
    esp_err_t err = config_load(&cfg);
    if (err != ESP_OK)
    {
        config_load_defaults(&cfg);
    }
    cfg_lock();
    s_cfg = cfg;
    cfg_unlock();

    update_mdns_name();
    return ESP_OK;
}

esp_err_t setup_mode_start(void)
{
    if (s_active)
        return ESP_OK;

    s_sta_only_mode = false;
    esp_err_t err = setup_wifi_start();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Wi-Fi AP start failed: %s", esp_err_to_name(err));
        return err;
    }
    err = setup_http_start();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "HTTP start failed: %s", esp_err_to_name(err));
        return err;
    }

    led_status_set_setup(true);
    s_active = true;
    ESP_LOGI(TAG, "SETUP_MODE active");
    return ESP_OK;
}

esp_err_t setup_mode_autostart(void)
{
    if (s_active)
        return ESP_OK;

    uint8_t boot_mode = WIFI_BOOT_AP;
    bool has_ssid = false;
    cfg_lock();
    boot_mode = s_cfg.wifi_boot_mode;
    has_ssid = (s_cfg.sta_ssid[0] != '\0');
    cfg_unlock();

    if (boot_mode == WIFI_BOOT_AP)
    {
        return setup_mode_start();
    }

    if (boot_mode == WIFI_BOOT_STA)
    {
        if (!has_ssid)
        {
            led_status_set_wifi(false);
            return ESP_OK;
        }
        return setup_sta_only_start();
    }

    return ESP_OK;
}

bool setup_mode_is_active(void)
{
    return s_active;
}

bool setup_mode_is_sta_connected(void)
{
    bool connected = false;
    state_lock();
    connected = s_sta_connected;
    state_unlock();
    return connected;
}

esp_err_t setup_mode_get_sta_ip(char *out, size_t out_len)
{
    if (!out || out_len == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    state_lock();
    strncpy(out, s_sta_ip, out_len);
    state_unlock();
    out[out_len - 1] = '\0';
    return ESP_OK;
}
