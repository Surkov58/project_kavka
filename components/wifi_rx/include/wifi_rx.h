#ifndef WIFI_RX_H
#define WIFI_RX_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// Start Wi-Fi in promiscuous mode and listen on one channel
void wifi_rx_start(uint8_t channel);

// Number of beacon frames received since start
uint32_t wifi_rx_get_beacon_count(void);

// Find the RID element in a beacon frame.
// len = frame length without the 4 byte FCS.
// Returns true if found: *counter = message counter,
// *pack = start of the message pack, *pack_len = its length.
bool wifi_rx_find_beacon_rid(const uint8_t *frame, size_t len,
                             uint8_t *counter, const uint8_t **pack, size_t *pack_len);

#endif // WIFI_RX_H