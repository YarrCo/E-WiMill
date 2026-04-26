#include "config_store.h"

#include <string.h>

#include "nvs.h"
#include "nvs_flash.h"

static const char *k_namespace = "wimill";
static const uint8_t k_no_active_profile = 0xFF;

typedef struct {
    char ssid[CONFIG_STA_SSID_LEN];
    char psk[CONFIG_STA_PSK_LEN];
    uint8_t valid;
} legacy_wifi_profile_t;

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

void config_load_defaults(wimill_config_t *cfg)
{
    if (!cfg) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    copy_str(cfg->dev_name, sizeof(cfg->dev_name), "E-WiMill");
    copy_str(cfg->sta_ssid, sizeof(cfg->sta_ssid), "");
    copy_str(cfg->sta_psk, sizeof(cfg->sta_psk), "");
    cfg->wifi_profile_active = k_no_active_profile;
    copy_str(cfg->last_sta_ip, sizeof(cfg->last_sta_ip), "0.0.0.0");
    copy_str(cfg->server_url, sizeof(cfg->server_url), CONFIG_SERVER_URL_DEFAULT);
    cfg->web_port = 8080;
    cfg->poll_interval_sec = CONFIG_POLL_INTERVAL_DEFAULT;
    cfg->server_enabled = 1;
    cfg->wifi_boot_mode = WIFI_BOOT_AP;
    cfg->usb_trace_mode = CONFIG_USB_TRACE_MODE_DEFAULT;
    cfg->usb_trace_interval_ms = CONFIG_USB_TRACE_INTERVAL_MS_DEFAULT;
}

static bool valid_profile_index(uint8_t index)
{
    return index < CONFIG_WIFI_PROFILE_MAX;
}

static void clear_profile_slot(wifi_profile_t *profile)
{
    if (!profile) {
        return;
    }
    memset(profile, 0, sizeof(*profile));
}

static void migrate_legacy_profiles(wifi_profile_t *dst, const legacy_wifi_profile_t *src, size_t count)
{
    size_t limit = count < CONFIG_WIFI_PROFILE_MAX ? count : CONFIG_WIFI_PROFILE_MAX;
    size_t i;
    for (i = 0; i < limit; ++i) {
        memset(&dst[i], 0, sizeof(dst[i]));
        copy_str(dst[i].ssid, sizeof(dst[i].ssid), src[i].ssid);
        copy_str(dst[i].psk, sizeof(dst[i].psk), src[i].psk);
        dst[i].valid = src[i].valid;
        dst[i].has_preferred_bssid = 0;
    }
}

void config_normalize(wimill_config_t *cfg)
{
    int active = -1;
    int first_valid = -1;
    int i;

    if (!cfg) {
        return;
    }

    for (i = 0; i < CONFIG_WIFI_PROFILE_MAX; ++i) {
        cfg->wifi_profiles[i].ssid[CONFIG_STA_SSID_LEN - 1] = '\0';
        cfg->wifi_profiles[i].psk[CONFIG_STA_PSK_LEN - 1] = '\0';
        if (cfg->wifi_profiles[i].valid && cfg->wifi_profiles[i].ssid[0] != '\0') {
            if (first_valid < 0) {
                first_valid = i;
            }
        } else {
            clear_profile_slot(&cfg->wifi_profiles[i]);
        }
    }

    if (valid_profile_index(cfg->wifi_profile_active) &&
        cfg->wifi_profiles[cfg->wifi_profile_active].valid &&
        cfg->wifi_profiles[cfg->wifi_profile_active].ssid[0] != '\0') {
        active = cfg->wifi_profile_active;
    } else {
        active = -1;
    }

    if (active < 0 && cfg->sta_ssid[0] != '\0') {
        clear_profile_slot(&cfg->wifi_profiles[0]);
        copy_str(cfg->wifi_profiles[0].ssid, sizeof(cfg->wifi_profiles[0].ssid), cfg->sta_ssid);
        copy_str(cfg->wifi_profiles[0].psk, sizeof(cfg->wifi_profiles[0].psk), cfg->sta_psk);
        cfg->wifi_profiles[0].valid = 1;
        active = 0;
        if (first_valid < 0) {
            first_valid = 0;
        }
    }

    if (active < 0) {
        active = first_valid;
    }

    if (active >= 0) {
        cfg->wifi_profile_active = (uint8_t)active;
        copy_str(cfg->sta_ssid, sizeof(cfg->sta_ssid), cfg->wifi_profiles[active].ssid);
        copy_str(cfg->sta_psk, sizeof(cfg->sta_psk), cfg->wifi_profiles[active].psk);
    } else {
        cfg->wifi_profile_active = k_no_active_profile;
        copy_str(cfg->sta_ssid, sizeof(cfg->sta_ssid), "");
        copy_str(cfg->sta_psk, sizeof(cfg->sta_psk), "");
    }
}

int config_wifi_profile_count(const wimill_config_t *cfg)
{
    int count = 0;
    int i;
    if (!cfg) {
        return 0;
    }
    for (i = 0; i < CONFIG_WIFI_PROFILE_MAX; ++i) {
        if (cfg->wifi_profiles[i].valid && cfg->wifi_profiles[i].ssid[0] != '\0') {
            ++count;
        }
    }
    return count;
}

esp_err_t config_wifi_profile_upsert(wimill_config_t *cfg, const char *ssid, const char *psk, int *out_index)
{
    int free_index = -1;
    int match_index = -1;
    int i;

    if (!cfg || !ssid || ssid[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }

    for (i = 0; i < CONFIG_WIFI_PROFILE_MAX; ++i) {
        if (cfg->wifi_profiles[i].valid && strcmp(cfg->wifi_profiles[i].ssid, ssid) == 0) {
            match_index = i;
            break;
        }
        if (free_index < 0 && !cfg->wifi_profiles[i].valid) {
            free_index = i;
        }
    }

    if (match_index < 0) {
        if (free_index < 0) {
            return ESP_ERR_NO_MEM;
        }
        match_index = free_index;
    }

    clear_profile_slot(&cfg->wifi_profiles[match_index]);
    copy_str(cfg->wifi_profiles[match_index].ssid, sizeof(cfg->wifi_profiles[match_index].ssid), ssid);
    copy_str(cfg->wifi_profiles[match_index].psk, sizeof(cfg->wifi_profiles[match_index].psk), psk ? psk : "");
    cfg->wifi_profiles[match_index].valid = 1;
    cfg->wifi_profile_active = (uint8_t)match_index;
    config_normalize(cfg);
    if (out_index) {
        *out_index = match_index;
    }
    return ESP_OK;
}

esp_err_t config_wifi_profile_activate(wimill_config_t *cfg, uint8_t index)
{
    if (!cfg || !valid_profile_index(index) || !cfg->wifi_profiles[index].valid ||
        cfg->wifi_profiles[index].ssid[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    cfg->wifi_profile_active = index;
    config_normalize(cfg);
    return ESP_OK;
}

esp_err_t config_wifi_profile_set_bssid(wimill_config_t *cfg, uint8_t index, const uint8_t *bssid, bool enable)
{
    if (!cfg || !valid_profile_index(index) || !cfg->wifi_profiles[index].valid ||
        cfg->wifi_profiles[index].ssid[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    if (enable) {
        if (!bssid) {
            return ESP_ERR_INVALID_ARG;
        }
        memcpy(cfg->wifi_profiles[index].preferred_bssid, bssid, 6);
        cfg->wifi_profiles[index].has_preferred_bssid = 1;
    } else {
        memset(cfg->wifi_profiles[index].preferred_bssid, 0, sizeof(cfg->wifi_profiles[index].preferred_bssid));
        cfg->wifi_profiles[index].has_preferred_bssid = 0;
    }
    config_normalize(cfg);
    return ESP_OK;
}

esp_err_t config_wifi_profile_delete(wimill_config_t *cfg, uint8_t index)
{
    if (!cfg || !valid_profile_index(index)) {
        return ESP_ERR_INVALID_ARG;
    }
    clear_profile_slot(&cfg->wifi_profiles[index]);
    if (cfg->wifi_profile_active == index) {
        cfg->wifi_profile_active = k_no_active_profile;
    }
    config_normalize(cfg);
    return ESP_OK;
}

static esp_err_t read_str(nvs_handle_t nvs, const char *key, char *out, size_t out_len)
{
    size_t required = out_len;
    esp_err_t err = nvs_get_str(nvs, key, out, &required);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err == ESP_OK) {
        out[out_len - 1] = '\0';
    }
    return err;
}

esp_err_t config_load(wimill_config_t *cfg)
{
    if (!cfg) {
        return ESP_ERR_INVALID_ARG;
    }

    config_load_defaults(cfg);

    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open(k_namespace, NVS_READONLY, &nvs);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }

    err = read_str(nvs, "dev_name", cfg->dev_name, sizeof(cfg->dev_name));
    if (err != ESP_OK) {
        nvs_close(nvs);
        return err;
    }
    err = read_str(nvs, "sta_ssid", cfg->sta_ssid, sizeof(cfg->sta_ssid));
    if (err != ESP_OK) {
        nvs_close(nvs);
        return err;
    }
    err = read_str(nvs, "sta_psk", cfg->sta_psk, sizeof(cfg->sta_psk));
    if (err != ESP_OK) {
        nvs_close(nvs);
        return err;
    }
    err = read_str(nvs, "last_sta_ip", cfg->last_sta_ip, sizeof(cfg->last_sta_ip));
    if (err != ESP_OK) {
        nvs_close(nvs);
        return err;
    }
    err = read_str(nvs, "server_url", cfg->server_url, sizeof(cfg->server_url));
    if (err != ESP_OK) {
        nvs_close(nvs);
        return err;
    }

    uint8_t server_enabled = cfg->server_enabled;
    err = nvs_get_u8(nvs, "server_en", &server_enabled);
    if (err == ESP_OK) {
        cfg->server_enabled = server_enabled ? 1 : 0;
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(nvs);
        return err;
    }

    uint8_t boot = cfg->wifi_boot_mode;
    err = nvs_get_u8(nvs, "wifi_boot", &boot);
    if (err == ESP_OK) {
        if (boot > WIFI_BOOT_STA) {
            boot = WIFI_BOOT_AP;
        }
        cfg->wifi_boot_mode = boot;
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(nvs);
        return err;
    }

    uint16_t port = 0;
    err = nvs_get_u16(nvs, "web_port", &port);
    if (err == ESP_OK) {
        cfg->web_port = port;
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(nvs);
        return err;
    }

    int32_t poll_interval = cfg->poll_interval_sec;
    err = nvs_get_i32(nvs, "poll_sec", &poll_interval);
    if (err == ESP_OK) {
        cfg->poll_interval_sec = (poll_interval > 0) ? (int)poll_interval : CONFIG_POLL_INTERVAL_DEFAULT;
    } else if (err != ESP_ERR_NVS_NOT_FOUND) {
        nvs_close(nvs);
        return err;
    }

    if (cfg->server_url[0] == '\0') {
        copy_str(cfg->server_url, sizeof(cfg->server_url), CONFIG_SERVER_URL_DEFAULT);
    }
    if (cfg->poll_interval_sec <= 0) {
        cfg->poll_interval_sec = CONFIG_POLL_INTERVAL_DEFAULT;
    }

    {
        uint8_t trace_mode = cfg->usb_trace_mode;
        err = nvs_get_u8(nvs, "trace_mode", &trace_mode);
        if (err == ESP_OK) {
            cfg->usb_trace_mode = trace_mode;
        } else if (err != ESP_ERR_NVS_NOT_FOUND) {
            nvs_close(nvs);
            return err;
        }
    }

    {
        uint32_t trace_interval = cfg->usb_trace_interval_ms;
        err = nvs_get_u32(nvs, "trace_int", &trace_interval);
        if (err == ESP_OK) {
            cfg->usb_trace_interval_ms = trace_interval;
        } else if (err != ESP_ERR_NVS_NOT_FOUND) {
            nvs_close(nvs);
            return err;
        }
    }

    {
        size_t required = 0;
        err = nvs_get_blob(nvs, "wifi_prof", NULL, &required);
        if (err == ESP_OK) {
            if (required == sizeof(cfg->wifi_profiles)) {
                err = nvs_get_blob(nvs, "wifi_prof", cfg->wifi_profiles, &required);
            } else if (required == sizeof(legacy_wifi_profile_t) * CONFIG_WIFI_PROFILE_MAX) {
                legacy_wifi_profile_t legacy[CONFIG_WIFI_PROFILE_MAX];
                err = nvs_get_blob(nvs, "wifi_prof", legacy, &required);
                if (err == ESP_OK) {
                    migrate_legacy_profiles(cfg->wifi_profiles, legacy, CONFIG_WIFI_PROFILE_MAX);
                }
            } else {
                err = ESP_ERR_NVS_INVALID_LENGTH;
            }
        }
        if (err != ESP_OK && err != ESP_ERR_NVS_NOT_FOUND) {
            nvs_close(nvs);
            return err;
        }
    }

    {
        uint8_t active = cfg->wifi_profile_active;
        err = nvs_get_u8(nvs, "wifi_act", &active);
        if (err == ESP_OK) {
            cfg->wifi_profile_active = active;
        } else if (err != ESP_ERR_NVS_NOT_FOUND) {
            nvs_close(nvs);
            return err;
        }
    }

    nvs_close(nvs);
    config_normalize(cfg);
    return ESP_OK;
}

esp_err_t config_save(const wimill_config_t *cfg)
{
    wimill_config_t tmp;
    if (!cfg) {
        return ESP_ERR_INVALID_ARG;
    }

    tmp = *cfg;
    config_normalize(&tmp);

    nvs_handle_t nvs = 0;
    esp_err_t err = nvs_open(k_namespace, NVS_READWRITE, &nvs);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_str(nvs, "dev_name", tmp.dev_name);
    if (err == ESP_OK) err = nvs_set_str(nvs, "sta_ssid", tmp.sta_ssid);
    if (err == ESP_OK) err = nvs_set_str(nvs, "sta_psk", tmp.sta_psk);
    if (err == ESP_OK) err = nvs_set_str(nvs, "last_sta_ip", tmp.last_sta_ip);
    if (err == ESP_OK) err = nvs_set_str(nvs, "server_url", tmp.server_url);
    if (err == ESP_OK) err = nvs_set_u8(nvs, "server_en", tmp.server_enabled ? 1 : 0);
    if (err == ESP_OK) err = nvs_set_u8(nvs, "wifi_boot", tmp.wifi_boot_mode);
    if (err == ESP_OK) err = nvs_set_u16(nvs, "web_port", tmp.web_port);
    if (err == ESP_OK) err = nvs_set_i32(nvs, "poll_sec", tmp.poll_interval_sec);
    if (err == ESP_OK) err = nvs_set_u8(nvs, "trace_mode", tmp.usb_trace_mode);
    if (err == ESP_OK) err = nvs_set_u32(nvs, "trace_int", tmp.usb_trace_interval_ms);
    if (err == ESP_OK) err = nvs_set_blob(nvs, "wifi_prof", tmp.wifi_profiles, sizeof(tmp.wifi_profiles));
    if (err == ESP_OK) err = nvs_set_u8(nvs, "wifi_act", tmp.wifi_profile_active);
    if (err == ESP_OK) err = nvs_commit(nvs);

    nvs_close(nvs);
    return err;
}
