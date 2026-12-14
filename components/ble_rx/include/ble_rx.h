#ifndef BLE_RX_H
#define BLE_RX_H

#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Start passive BLE scanning. Found RID frames are sent to the queue as rid_raw_frame_t.
void ble_rx_start(QueueHandle_t queue);

// Number of BLE advertising reports received since start
uint32_t ble_rx_get_adv_count(void);
// Number of reports received on Coded PHY (BLE 5 Long Range)
uint32_t ble_rx_get_coded_count(void);

#endif // BLE_RX_H