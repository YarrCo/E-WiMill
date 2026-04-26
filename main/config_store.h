#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#define CONFIG_DEV_NAME_LEN 32
#define CONFIG_STA_SSID_LEN 33
#define CONFIG_STA_PSK_LEN 65
#define CONFIG_LAST_IP_LEN 16
#define CONFIG_SERVER_URL_LEN 128
#define CONFIG_WIFI_PROFILE_MAX 5

#define CONFIG_SERVER_URL_DEFAULT "http://192.168.1.48:8000"
#define CONFIG_POLL_INTERVAL_DEFAULT 5
#define CONFIG_USB_TRACE_MODE_DEFAULT 2
#define CONFIG_USB_TRACE_INTERVAL_MS_DEFAULT 500

typedef enum {
    WIFI_BOOT_AP = 0,
    WIFI_BOOT_STA = 1,
} wifi_boot_mode_t;

typedef struct {
    char ssid[CONFIG_STA_SSID_LEN];
    char psk[CONFIG_STA_PSK_LEN];
    uint8_t valid;
    uint8_t preferred_bssid[6];
    uint8_t has_preferred_bssid;
} wifi_profile_t;

typedef struct {
    char dev_name[CONFIG_DEV_NAME_LEN];
    char sta_ssid[CONFIG_STA_SSID_LEN];
    char sta_psk[CONFIG_STA_PSK_LEN];
    wifi_profile_t wifi_profiles[CONFIG_WIFI_PROFILE_MAX];
    uint8_t wifi_profile_active;
    uint16_t web_port;
    char last_sta_ip[CONFIG_LAST_IP_LEN];
    char server_url[CONFIG_SERVER_URL_LEN];
    int poll_interval_sec;
    uint8_t server_enabled;
    uint8_t wifi_boot_mode;
    uint8_t usb_trace_mode;
    uint32_t usb_trace_interval_ms;
} wimill_config_t;

void config_load_defaults(wimill_config_t *cfg);
void config_normalize(wimill_config_t *cfg);
int config_wifi_profile_count(const wimill_config_t *cfg);
esp_err_t config_wifi_profile_upsert(wimill_config_t *cfg, const char *ssid, const char *psk, int *out_index);
esp_err_t config_wifi_profile_activate(wimill_config_t *cfg, uint8_t index);
esp_err_t config_wifi_profile_set_bssid(wimill_config_t *cfg, uint8_t index, const uint8_t *bssid, bool enable);
esp_err_t config_wifi_profile_delete(wimill_config_t *cfg, uint8_t index);
esp_err_t config_load(wimill_config_t *cfg);
esp_err_t config_save(const wimill_config_t *cfg);
