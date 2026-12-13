#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "main";

void app_main(void)
{
    int pocitadlo = 0;
    while (1) {
        ESP_LOGI(TAG, "Bezim! pocitadlo = %d", pocitadlo++);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}