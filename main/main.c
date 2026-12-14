#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "wifi_rx.h"
#include "rid_parser.h"
#include "freertos/queue.h"
#include "ble_rx.h"
#include "drone_tracker.h"
#include "esp_timer.h"
#define RID_QUEUE_LEN     10
#define RID_TASK_STACK    4096   // bytes (ESP-IDF counts stack in bytes)
#define RID_TASK_PRIORITY 5
#define RID_TASK_WAIT_MS  1000   // max wait for a frame; then old drones are expired
#define CAPTURE_LOG_PERIOD_S 10     // print capture statistics every 10 s
static const char *TAG = "main";


// Short name of the transport for the log
static const char *rid_transport_str(rid_transport_t transport)
{
    switch (transport) {
    case RID_TRANSPORT_BLE4_LEGACY: return "BLE 4";
    case RID_TRANSPORT_BLE5:        return "BLE 5";
    case RID_TRANSPORT_WIFI_BEACON: return "beacon";
    case RID_TRANSPORT_WIFI_NAN:    return "NAN";
    default:                        return "unknown";
    }
}

// Capture statistics for one transport (measurements for chapter 7)
typedef struct {
    bool     has_prev;        // a counter value was received before
    uint8_t  prev_counter;    // last received counter value
    uint32_t updates;         // received new data (new counter values)
    uint32_t lost;            // counter values that were skipped
} capture_stats_t;

// One entry per transport (index = rid_transport_t)
static capture_stats_t s_capture[DRONE_TRACKER_TRANSPORT_COUNT];

// Count one new data update and the counter values lost since the last one
static void capture_count(rid_transport_t transport, uint8_t counter)
{
    capture_stats_t *st = &s_capture[transport];
        if (st->has_prev) {
        uint8_t delta = (uint8_t)(counter - st->prev_counter);
        if (delta > 1) {
            st->lost += delta - 1;    // counter values between the two were not received
        }
    }
    st->updates++;
    st->prev_counter = counter;
    st->has_prev = true;
}

// Print the capture statistics (Wi-Fi beacon, NAN, BLE 5)
static void capture_log(void)
{
    const rid_transport_t list[] = { RID_TRANSPORT_WIFI_BEACON, RID_TRANSPORT_WIFI_NAN,
                                     RID_TRANSPORT_BLE5 };
    for (size_t i = 0; i < sizeof(list) / sizeof(list[0]); i++) {
        const capture_stats_t *st = &s_capture[list[i]];
        uint32_t total = st->updates + st->lost;
        uint32_t percent = (total > 0) ? (st->updates * 100) / total : 0;
        ESP_LOGI(TAG, "Capture %s: %lu updates, %lu lost (%lu %%)",
                 rid_transport_str(list[i]), (unsigned long)st->updates,
                 (unsigned long)st->lost, (unsigned long)percent);
    }
}

static void rid_task(void *arg)
{
    QueueHandle_t queue = (QueueHandle_t)arg;
    rid_raw_frame_t frame;
    static ODID_UAS_Data uas;   // big struct, keep it off the stack

       uint32_t index = 0;

    while (1) {
        // Wait at most RID_TASK_WAIT_MS, so old drones expire also when nothing is received
        if (xQueueReceive(queue, &frame, pdMS_TO_TICKS(RID_TASK_WAIT_MS)) == pdTRUE) {
            drone_update_status_t upd = drone_tracker_update(&frame, &index);

            // Only new data is parsed; a duplicate (same counter) carries the same data
            if (upd == DRONE_UPDATE_NEW || upd == DRONE_UPDATE_EXISTING) {
                rid_parse_status_t status = rid_parser_parse(&frame, &uas);
                if (status == RID_PARSE_OK) {
                    drone_tracker_merge_data(index, &uas);
                }
                
                // Capture statistics (BLE 4 has one counter per message type, so it is left out)
                if (frame.transport != RID_TRANSPORT_BLE4_LEGACY) {
                    capture_count(frame.transport, frame.msg_counter);
                }

                ESP_LOGI(TAG, "RID frame (%s): ch %u, RSSI %d, counter %u, "
                         "MAC %02X:%02X:%02X:%02X:%02X:%02X, status %s",
                         rid_transport_str(frame.transport),
                         (unsigned)frame.wifi_channel, frame.rssi, (unsigned)frame.msg_counter,
                         frame.src_mac[0], frame.src_mac[1], frame.src_mac[2],
                         frame.src_mac[3], frame.src_mac[4], frame.src_mac[5],
                         rid_parser_status_str(status));
                if (status == RID_PARSE_OK && uas.BasicIDValid[0]) {
                    ESP_LOGI(TAG, "UAS ID: %s", uas.BasicID[0].UASID);
                }
            }
        }

        // Runs after every frame and after every timeout
        drone_tracker_expire(esp_timer_get_time());
    }
}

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

    QueueHandle_t queue = xQueueCreate(RID_QUEUE_LEN, sizeof(rid_raw_frame_t));
    if (queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queue");
        return;
    }
        drone_tracker_init();
        if (xTaskCreate(rid_task, "rid_task", RID_TASK_STACK, queue, RID_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create rid_task");
        return;
    }

    ble_rx_start(queue);

    wifi_rx_start(6, queue);    // listen on channel 6
    wifi_rx_start_channel_hop();
    uint32_t loop_count = 0;       // seconds since start (one loop = 1 s)
    while (1) {
        ESP_LOGI(TAG, "Beacons received: %lu", (unsigned long)wifi_rx_get_beacon_count());
        ESP_LOGI(TAG, "Action frames received: %lu", (unsigned long)wifi_rx_get_action_count());
        ESP_LOGI(TAG, "RID frames dropped: %lu", (unsigned long)wifi_rx_get_dropped_count());
        ESP_LOGI(TAG, "BLE adv reports: %lu", (unsigned long)ble_rx_get_adv_count());
        ESP_LOGI(TAG, "BLE Coded PHY reports: %lu", (unsigned long)ble_rx_get_coded_count());
        ESP_LOGI(TAG, "BLE RID frames dropped: %lu", (unsigned long)ble_rx_get_dropped_count());
        ESP_LOGI(TAG, "Drones: %lu, table full: %lu",
                 (unsigned long)drone_tracker_get_count(),
                 (unsigned long)drone_tracker_get_table_full_count());
        if (++loop_count % CAPTURE_LOG_PERIOD_S == 0) {
            capture_log();
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}