#include <stdio.h>

#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "button_longpress.h"
#include "cli.h"
#include "file_queue.h"
#include "led_status.h"
#include "msc.h"
#include "server_client.h"
#include "setup_mode.h"
#include "wimill_pins.h"

#define TAG "APP"
#define STARTUP_TASK_STACK 12288
#define STARTUP_TASK_PRIO 5

static void setup_button_cb(void *ctx)
{
    (void)ctx;
    ESP_LOGI(TAG, "Setup button long-press detected");
    if (setup_mode_is_active()) {
        esp_err_t err = setup_mode_request_sta_restart();
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Setup exit to STA failed: %s", esp_err_to_name(err));
        }
        return;
    }
    setup_mode_start();
}

static void startup_task(void *ctx)
{
    (void)ctx;

    esp_err_t err = file_queue_prepare_boot_manifest();
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Boot file manifest failed: %s", esp_err_to_name(err));
    }

    err = server_client_prepare_boot_snapshot();
    if (err != ESP_OK)
    {
        ESP_LOGW(TAG, "Boot file snapshot failed: %s", esp_err_to_name(err));
    }

    err = msc_init();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "MSC init failed: %s", esp_err_to_name(err));
        led_status_set(LED_STATE_ERROR);
        vTaskDelete(NULL);
        return;
    }

    err = server_client_start();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "Server client start failed: %s", esp_err_to_name(err));
    }

    vTaskDelete(NULL);
}

void app_main(void)
{
    // Fix for slow USB init: silence the noisy drivers!
    esp_log_level_set("sdspi_transaction", ESP_LOG_ERROR);
    esp_log_level_set("sdspi_host", ESP_LOG_ERROR);
    esp_log_level_set("sdmmc_req", ESP_LOG_ERROR);
    esp_log_level_set("sdmmc_cmd", ESP_LOG_ERROR);
    esp_log_level_set("sdmmc_init", ESP_LOG_ERROR);

    ESP_LOGI(TAG, "E-WiMill Zero port: SDMMC 1-bit + USB MSC + server client");
    ESP_LOGI(TAG, "SDMMC pins - DAT3:%d CLK:%d CMD:%d D0:%d", WIMILL_PIN_SD_CS, WIMILL_PIN_SD_SCK,
             WIMILL_PIN_SD_MOSI, WIMILL_PIN_SD_MISO);
    ESP_LOGI(TAG, "Setup button GPIO%d, RGB GPIO%d", WIMILL_PIN_SETUP_BTN, WIMILL_RGB_GPIO);
    ESP_LOGI(TAG, "SD freq: %u kHz", WIMILL_SD_FREQ_KHZ_DEFAULT);

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(err));
    }

    led_status_init();
    led_status_set(LED_STATE_BOOT);

    err = setup_mode_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Setup mode init failed: %s", esp_err_to_name(err));
    }

    err = setup_mode_autostart();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Setup mode autostart failed: %s", esp_err_to_name(err));
    }

    err = button_longpress_init(WIMILL_PIN_SETUP_BTN, 5000, 40, setup_button_cb, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Button init failed: %s", esp_err_to_name(err));
    }

    err = cli_start();
    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "CLI start failed: %s", esp_err_to_name(err));
    }

    if (xTaskCreate(startup_task, "startup_task", STARTUP_TASK_STACK, NULL,
                    STARTUP_TASK_PRIO, NULL) != pdPASS)
    {
        ESP_LOGE(TAG, "Failed to create startup task");
        led_status_set(LED_STATE_ERROR);
    }

    while (true)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
