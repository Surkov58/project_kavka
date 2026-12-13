#include "wifi_rx.h"
#include "esp_wifi.h"
#include "esp_log.h"

static const char *TAG = "wifi_rx";

// First byte of a beacon frame (frame control)
#define WIFI_FRAME_BEACON 0x80

// Number of received beacons (written by the callback)
static volatile uint32_t s_beacon_count = 0;

// Called by the Wi-Fi driver for every received frame. Must be short.
static void wifi_rx_callback(void *buf, wifi_promiscuous_pkt_type_t type)
{
    if (type != WIFI_PKT_MGMT) {
        return;
    }
    const wifi_promiscuous_pkt_t *pkt = (const wifi_promiscuous_pkt_t *)buf;

    if (pkt->payload[0] == WIFI_FRAME_BEACON) {
        s_beacon_count++;
    }
 
}

void wifi_rx_start(uint8_t channel)
{
    // Start Wi-Fi without station or access point mode (we only listen)
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));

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