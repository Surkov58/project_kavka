#ifndef WIFI_RX_H
#define WIFI_RX_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Start the sniffer. Found RID frames are sent to the queue as rid_raw_frame_t.
void wifi_rx_start(uint8_t channel, QueueHandle_t queue); 

// Start a task that switches channels 1-13 (call after wifi_rx_start)
void wifi_rx_start_channel_hop(void);

// Number of RID frames lost because the queue was full.
uint32_t wifi_rx_get_dropped_count(void);

// Number of beacon frames received since start
uint32_t wifi_rx_get_beacon_count(void);

// Number of action frames received since start (NAN uses action frames)
uint32_t wifi_rx_get_action_count(void);

// Find the RID element in a beacon frame.
// len = frame length without the 4 byte FCS.
// Returns true if found: *counter = message counter,
// *pack = start of the message pack, *pack_len = its length.
bool wifi_rx_find_beacon_rid(const uint8_t *frame, size_t len,
                             uint8_t *counter, const uint8_t **pack, size_t *pack_len);

                             
// Find the RID message pack in a NAN action frame.
// len = frame length without the 4 byte FCS. Outputs are the same as above.
bool wifi_rx_find_nan_rid(const uint8_t *frame, size_t len,
                          uint8_t *counter, const uint8_t **pack, size_t *pack_len);

 #endif // WIFI_RX_H