#ifndef BLE_RX_H
#define BLE_RX_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Start passive BLE scanning. Found RID frames are sent to the queue as rid_raw_frame_t.
void ble_rx_start(QueueHandle_t queue);

// Number of BLE advertising reports received since start
uint32_t ble_rx_get_adv_count(void);
// Number of reports received on Coded PHY (BLE 5 Long Range)
uint32_t ble_rx_get_coded_count(void);

// Number of BLE RID frames lost because the queue was full
uint32_t ble_rx_get_dropped_count(void);
// Find the RID message in BLE advertising data (AD structures).
// Returns true if found: *counter = message counter,
// *msg = start of the message (or message pack), *msg_len = its length.
bool ble_rx_find_rid(const uint8_t *data, size_t len,
                     uint8_t *counter, const uint8_t **msg, size_t *msg_len);

#endif // BLE_RX_H