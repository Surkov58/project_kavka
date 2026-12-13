#include "wifi_rx.h"
#include "esp_wifi.h"
#include "esp_log.h"
#include <string.h>
#include "esp_timer.h"
#include "rid_parser.h"
#include "freertos/task.h"
// Elements start after the MAC header (24 B) and fixed fields (12 B)
#define WIFI_BEACON_IE_START     36
#define WIFI_IE_VENDOR_SPECIFIC  0xDD
// CID (3 B) + vendor type (1 B) + counter (1 B)
#define RID_VENDOR_HEADER_LEN    5

// CID of CEN (FA-0B-BC) and vendor type 0x0D (EN 4709-002, table 20)
static const uint8_t RID_CID_AND_TYPE[4] = { 0xFA, 0x0B, 0xBC, 0x0D };
// NAN service discovery frame (EN 4709-002, table 18): byte positions
#define NAN_SDF_HEADER_POS        24   // category, action, Wi-Fi Alliance OUI, OUI type
#define NAN_ATTR_ID_POS           30   // first attribute (service descriptor)
#define NAN_SERVICE_ID_POS        33
#define NAN_SERVICE_INFO_LEN_POS  42   // length of counter + message pack
#define NAN_COUNTER_POS           43
#define NAN_PACK_POS              44
#define NAN_ATTR_SERVICE_DESCRIPTOR 0x03

// Public action (0x04), vendor specific (0x09), Wi-Fi Alliance OUI, NAN (0x13)
static const uint8_t NAN_SDF_HEADER[6] = { 0x04, 0x09, 0x50, 0x6F, 0x9A, 0x13 };
// Service ID of "org.opendroneid.remoteid" (EN 4709-002, table 18)
static const uint8_t RID_NAN_SERVICE_ID[6] = { 0x88, 0x69, 0x19, 0x9D, 0x92, 0x09 };
static const char *TAG = "wifi_rx";
static QueueHandle_t s_queue = NULL;
static volatile uint32_t s_dropped_count = 0;

// First byte of a beacon frame (frame control)
#define WIFI_FRAME_BEACON 0x80
// First byte of an action frame (NAN uses it)
#define WIFI_FRAME_ACTION 0xD0
// Every received frame ends with a 4 B checksum (FCS), sig_len includes it
#define WIFI_FCS_LEN         4
// Shortest beacon we can search: header + fixed fields + FCS
#define WIFI_MIN_FRAME_LEN   (WIFI_BEACON_IE_START + WIFI_FCS_LEN)
// Transmitter MAC address (Address 2) starts at byte 10
#define WIFI_SRC_MAC_OFFSET  10
#define WIFI_MAC_LEN         6
// Channel hopping (EN 4709-002): NAN only on channel 6, beacon on any channel
#define WIFI_NAN_CHANNEL        6
#define WIFI_DWELL_NAN_MS       1100   // dynamic data at least every 1 s (5.6)
#define WIFI_DWELL_OTHER_MS     250    // beacon interval <= 200 TU (5.6)
#define WIFI_HOP_TASK_STACK     3072   // bytes (ESP_LOGW needs stack)
#define WIFI_HOP_TASK_PRIORITY  5

// Visit order: channel 6 after every two other channels
static const uint8_t HOP_CHANNELS[] = { 6, 1, 2, 6, 3, 4, 6, 5, 7, 6, 8, 9, 6, 10, 11, 6, 12, 13 };
// Number of received action frames (written by the callback)
static volatile uint32_t s_action_count = 0;
// Number of received beacons (written by the callback)
static volatile uint32_t s_beacon_count = 0;

// Called by the Wi-Fi driver for every received frame. Must be short.
static void wifi_rx_callback(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (buf == NULL || type != WIFI_PKT_MGMT || s_queue == NULL) {
        return;
    }
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;
    if (pkt->rx_ctrl.rx_state != 0) {
        return;
    }

    if (pkt->rx_ctrl.sig_len < WIFI_MIN_FRAME_LEN) {
        return;
    }

    uint8_t counter;
    const uint8_t *pack;
    size_t pack_len;
    rid_transport_t transport;
    size_t frame_len = pkt->rx_ctrl.sig_len - WIFI_FCS_LEN;   // safe: checked above

    if (pkt->payload[0] == WIFI_FRAME_ACTION) {
        s_action_count++;
        if (!wifi_rx_find_nan_rid(pkt->payload, frame_len, &counter, &pack, &pack_len)) {
            return;     // no RID in this NAN action frame
        }
        transport = RID_TRANSPORT_WIFI_NAN;
    } else if (pkt->payload[0] == WIFI_FRAME_BEACON) {
        s_beacon_count++;
        if (!wifi_rx_find_beacon_rid(pkt->payload, frame_len, &counter, &pack, &pack_len)) {
            return;     // no RID in this beacon
        }
        transport = RID_TRANSPORT_WIFI_BEACON;
    } else {
        return;         // other frame types are not used
    }

    if (pack_len > RID_RAW_FRAME_MAX_LEN) {
        return;         // too long for our frame
    }

    rid_raw_frame_t frame = {0};
    memcpy(frame.data, pack, pack_len);
    frame.len = pack_len;
    frame.msg_counter = counter;
    memcpy(frame.src_mac, &pkt->payload[WIFI_SRC_MAC_OFFSET], WIFI_MAC_LEN);
    frame.rssi = pkt->rx_ctrl.rssi;
    frame.wifi_channel = pkt->rx_ctrl.channel;
    frame.transport = transport;
    frame.timestamp_us = esp_timer_get_time();

    if (xQueueSend(s_queue, &frame, 0) != pdTRUE) {
        s_dropped_count++;
    }
}

void wifi_rx_start(uint8_t channel, QueueHandle_t queue)
{
    if (queue == NULL) {
        ESP_LOGE(TAG, "Queue is NULL");
        return;
    }
    s_queue = queue;
    
    // Start Wi-Fi without station or access point mode (we only listen)
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    // Default country "01" allows only channels 1-11, Czech Republic allows 1-13
    ESP_ERROR_CHECK(esp_wifi_set_country_code("CZ", false));

    // Receive only management frames (beacons, action frames)
    wifi_promiscuous_filter_t filter = { .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT };
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_filter(&filter));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous_rx_cb(wifi_rx_callback));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE));

    ESP_LOGI(TAG, "Listening on channel %d", channel);
}

uint32_t wifi_rx_get_beacon_count(void)
{
    return s_beacon_count;
}

uint32_t wifi_rx_get_dropped_count(void)
{
    return s_dropped_count;

}

bool wifi_rx_find_beacon_rid(const uint8_t *frame, size_t len,
                             uint8_t *counter, const uint8_t **pack, size_t *pack_len)
{
    if (frame == NULL || counter == NULL || pack == NULL || pack_len == NULL ||
        len < WIFI_BEACON_IE_START) {
        return false;
    }

    size_t offset = WIFI_BEACON_IE_START;

    // Go through the elements: type (1 B), length (1 B), data
    while (offset + 2 <= len) {
        uint8_t ie_type = frame[offset];
        uint8_t ie_len  = frame[offset + 1];

        if (offset + 2 + ie_len > len) {
            // The element is broken, it would go beyond the frame length
            return false;
        }

        const uint8_t *ie_data = &frame[offset + 2];

        if (ie_type == WIFI_IE_VENDOR_SPECIFIC &&
            ie_len > RID_VENDOR_HEADER_LEN &&
            memcmp(ie_data, RID_CID_AND_TYPE, sizeof(RID_CID_AND_TYPE)) == 0) {
            *counter  = ie_data[4];
            *pack     = &ie_data[5];
            *pack_len = ie_len - RID_VENDOR_HEADER_LEN;
            return true;
        }

        offset += 2 + ie_len;   // jump to the next element
    }
    return false;
}

uint32_t wifi_rx_get_action_count(void)
{
    return s_action_count;
}

bool wifi_rx_find_nan_rid(const uint8_t *frame, size_t len,
                          uint8_t *counter, const uint8_t **pack, size_t *pack_len)
{
    if (frame == NULL || counter == NULL || pack == NULL || pack_len == NULL ||
        len < NAN_PACK_POS) {
        return false;
    }

    if (memcmp(&frame[NAN_SDF_HEADER_POS], NAN_SDF_HEADER, sizeof(NAN_SDF_HEADER)) != 0) {
        return false;
    }
    
    if (frame[NAN_ATTR_ID_POS] != NAN_ATTR_SERVICE_DESCRIPTOR ||
        memcmp(&frame[NAN_SERVICE_ID_POS], RID_NAN_SERVICE_ID, sizeof(RID_NAN_SERVICE_ID)) != 0) {
        return false;
    }
    

    size_t info_len = frame[NAN_SERVICE_INFO_LEN_POS];   // counter (1 B) + message pack

    if (info_len < 2 || NAN_COUNTER_POS + info_len > len) {
        return false;
    }
    

    *counter  = frame[NAN_COUNTER_POS];
    *pack     = &frame[NAN_PACK_POS];
    *pack_len = info_len - 1;
    return true;
}

// Task that switches Wi-Fi channels in the order of HOP_CHANNELS
static void wifi_rx_hop_task(void *arg)
{
    size_t index = 0;

    while (1) {
        uint8_t channel = HOP_CHANNELS[index];

        if (esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE) != ESP_OK) {
            ESP_LOGW(TAG, "Failed to set channel %d", channel);
        }

        // Stay longer on channel 6 (NAN), shorter on the others
        if (channel == WIFI_NAN_CHANNEL) {
            vTaskDelay(pdMS_TO_TICKS(WIFI_DWELL_NAN_MS));
        } else {
            vTaskDelay(pdMS_TO_TICKS(WIFI_DWELL_OTHER_MS));
        }

        // Next channel; after the last one start again from the first
        index++;
        if (index >= sizeof(HOP_CHANNELS)) {
            index = 0;
        }
    }
}

void wifi_rx_start_channel_hop(void)
{
    if (xTaskCreate(wifi_rx_hop_task, "wifi_hop", WIFI_HOP_TASK_STACK, NULL,
                    WIFI_HOP_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create hop task");
        return;
    }
    ESP_LOGI(TAG, "Channel hopping started");
}