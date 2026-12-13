#ifndef WIFI_RX_H
#define WIFI_RX_H

#include <stdint.h>

// Start Wi-Fi in promiscuous mode and listen on one channel
void wifi_rx_start(uint8_t channel);

// Number of beacon frames received since start
uint32_t wifi_rx_get_beacon_count(void);

#endif // WIFI_RX_H