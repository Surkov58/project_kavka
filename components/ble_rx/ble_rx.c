#include "ble_rx.h"
#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"

static const char *TAG = "ble_rx";
static QueueHandle_t s_queue = NULL;

// Number of received advertising reports (written by the event handler)
static volatile uint32_t s_adv_count = 0;

// Called by NimBLE for scan results and other GAP events. Must be short.
static int ble_rx_gap_event(struct ble_gap_event *event, void *arg)
{
    if (event == NULL) {
        return 0;
    }

    if (event->type == BLE_GAP_EVENT_DISC) {
        s_adv_count++;
    }

    return 0;
}

// Start scanning. Passive = we only listen, we never send scan requests.
static void ble_rx_scan_start(void)
{
    uint8_t own_addr_type;
    if (ble_hs_id_infer_auto(0, &own_addr_type) != 0) {
        ESP_LOGE(TAG, "Cannot get own address type");
        return;
    }

    struct ble_gap_disc_params params = {0};
    params.passive = 1;
    params.filter_duplicates = 0;
    // itvl = 0 and window = 0 mean "use stack defaults"

    int rc = ble_gap_disc(own_addr_type, BLE_HS_FOREVER, &params, ble_rx_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "Scan start failed: %d", rc);
        return;
    }
    ESP_LOGI(TAG, "Passive scan started");
}

// NimBLE is ready (host and controller are in sync)
static void ble_rx_on_sync(void)
{
    if (ble_hs_util_ensure_addr(0) != 0) {
        ESP_LOGE(TAG, "No BLE address");
        return;
    }
    ble_rx_scan_start();
}

// NimBLE had to reset (for example after a controller error)
static void ble_rx_on_reset(int reason)
{
    ESP_LOGE(TAG, "NimBLE reset, reason %d", reason);
}

// Task that runs the NimBLE host
static void ble_rx_host_task(void *param)
{
    nimble_port_run();              // returns only after nimble_port_stop()
    nimble_port_freertos_deinit();
}

void ble_rx_start(QueueHandle_t queue)
{
    if (queue == NULL) {
        ESP_LOGE(TAG, "Queue is NULL");
        return;
    }
    s_queue = queue;

    if (nimble_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "NimBLE init failed");
        return;
    }
    ble_hs_cfg.reset_cb = ble_rx_on_reset;
    ble_hs_cfg.sync_cb = ble_rx_on_sync;
    nimble_port_freertos_init(ble_rx_host_task);
}

uint32_t ble_rx_get_adv_count(void)
{
    return s_adv_count;
}