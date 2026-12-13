#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "wifi_rx.h"

static const char *TAG = "main";

void app_main(void)
{
    // Wi-Fi needs NVS (it stores radio calibration data there)
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    // Wi-Fi driver sends its events to the default event loop
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    wifi_rx_start(6);

    while (1) {
        ESP_LOGI(TAG, "Beacons received: %lu", (unsigned long)wifi_rx_get_beacon_count());
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}