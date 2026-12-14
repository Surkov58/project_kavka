#include "ble_rx.h"
#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include <string.h>

// BLE advertising data (EN 4709-002, table 14)
#define BLE_AD_TYPE_SERVICE_DATA16  0x16   // service data, 16-bit UUID
// After the AD type: UUID 0xFFFA (little endian FA FF), app code 0x0D, counter
#define RID_BLE_HEADER_LEN          4
static const uint8_t RID_BLE_UUID_AND_APP[3] = { 0xFA, 0xFF, 0x0D };

static const char *TAG = "ble_rx";
static QueueHandle_t s_queue = NULL;

// Number of received advertising reports (written by the event handler)
static volatile uint32_t s_adv_count = 0;
// Number of reports received on Coded PHY (BLE 5 Long Range)
static volatile uint32_t s_coded_count = 0;

// Called by NimBLE for scan results and other GAP events. Must be short.
static int ble_rx_gap_event(struct ble_gap_event *event, void *arg)
{
    if (event == NULL) {
        return 0;
    }

    if (event->type == BLE_GAP_EVENT_EXT_DISC) {
        s_adv_count++;
        if (event->ext_disc.prim_phy == BLE_HCI_LE_PHY_CODED) {
            s_coded_count++;
        }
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

    // Same settings for 1M PHY (BLE 4, BLE 5) and Coded PHY (BLE 5 Long Range)
    struct ble_gap_ext_disc_params params = {0};
    params.passive = 1;              // only listen, never send scan requests
    // itvl = 0 and window = 0 mean "use stack defaults"

    // duration 0 = forever, no period, no duplicate filter, no filter policy, not limited
    int rc = ble_gap_ext_disc(own_addr_type, 0, 0, 0, 0, 0,
                              &params, &params, ble_rx_gap_event, NULL);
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

uint32_t ble_rx_get_coded_count(void)
{
    return s_coded_count;
}


bool ble_rx_find_rid(const uint8_t *data, size_t len,
                     uint8_t *counter, const uint8_t **msg, size_t *msg_len)
{
    if (data == NULL || counter == NULL || msg == NULL || msg_len == NULL) {
        return false;
    }

    size_t offset = 0;

    // Go through AD structures: length (1 B, counts type + data), type (1 B), data
    while (offset + 2 <= len) {
        uint8_t ad_len = data[offset];
        if (ad_len == 0) {
            return false;            // zero length = end of data (padding)
        }

        if (offset + 1 + ad_len > len) {
            return false;            // structure would go beyond the data
        }

        uint8_t ad_type = data[offset + 1];
        const uint8_t *ad_data = &data[offset + 2];   // after length and type
        size_t ad_data_len = ad_len - 1;              // without the type byte

        if (ad_type == BLE_AD_TYPE_SERVICE_DATA16 &&
            ad_data_len > RID_BLE_HEADER_LEN &&
            memcmp(ad_data, RID_BLE_UUID_AND_APP, sizeof(RID_BLE_UUID_AND_APP)) == 0) {
            *counter = ad_data[3];
            *msg = &ad_data[4];
            *msg_len = ad_data_len - RID_BLE_HEADER_LEN;
            return true;
        }

        offset += 1 + ad_len;        // jump to the next AD structure
    }
    return false;
}