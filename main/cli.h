#pragma once

#include <stdbool.h>

#include "esp_err.h"

esp_err_t cli_start(void);
void cli_print_help(void);
bool cli_is_busy(void);
