#include "file_queue.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

typedef struct {
    SemaphoreHandle_t mutex;
    file_queue_status_t status;
} file_queue_ctx_t;

static file_queue_ctx_t s_queue = {
    .mutex = NULL,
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

esp_err_t file_queue_init(void)
{
    if (!s_queue.mutex) {
        s_queue.mutex = xSemaphoreCreateMutex();
        if (!s_queue.mutex) {
            return ESP_ERR_NO_MEM;
        }
    }

    queue_lock();
    s_queue.status.initialized = true;
    queue_unlock();
    return ESP_OK;
}

void file_queue_deinit(void)
{
    if (!s_queue.mutex) {
        return;
    }

    queue_lock();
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
    if (!s_queue.mutex) {
        return;
    }

    queue_lock();
    *out_status = s_queue.status;
    queue_unlock();
}

size_t file_queue_get_items(file_queue_item_t *out_items, size_t max_items)
{
    (void)out_items;
    (void)max_items;
    return 0;
}

bool file_queue_has_pending(void)
{
    file_queue_status_t status = {0};
    file_queue_get_status(&status);
    return status.has_pending;
}
