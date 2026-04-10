#pragma once

#include <stddef.h>
#include <stdbool.h>

#include "esp_err.h"

esp_err_t setup_mode_init(void);
esp_err_t setup_mode_start(void);
esp_err_t setup_mode_autostart(void);
esp_err_t setup_mode_request_sta_restart(void);
bool setup_mode_is_active(void);
bool setup_mode_is_sta_connected(void);
esp_err_t setup_mode_get_sta_ip(char *out, size_t out_len);
