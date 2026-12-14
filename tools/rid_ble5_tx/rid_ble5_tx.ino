// Test transmitter: Remote ID over BLE 5 Long Range (Coded PHY)
// Based on the Arduino-ESP32 2.0.17 example BLE5_multi_advertising
#include <BLEDevice.h>
#include <BLEAdvertising.h>

BLEMultiAdvertising advert(1);   // one advertising instance

// Random static address (two top bits = 11)
static uint8_t addr[6] = {0xC0, 0xDE, 0x52, 0x00, 0x00, 0x05};

// AD structure: service data, UUID 0xFFFA, app code 0x0D, counter, message pack
static uint8_t adv_data[] = {
  0x21, 0x16, 0xFA, 0xFF, 0x0D,     // length 33, type 0x16, UUID FA FF, app code 0x0D
  0x00,                             // message counter (index 5)
  0xF2, 0x19, 0x01,                 // message pack, message size 25, 1 message
  0x02, 0x12,                       // Basic ID; ID type serial number, UA type multirotor
  'T','E','S','T','-','B','L','E','5','-','0','1',
  0, 0, 0, 0, 0, 0, 0, 0,           // UAS ID padded to 20 bytes
  0, 0, 0                           // reserved
};

void setup() {
  Serial.begin(115200);
  BLEDevice::init("");

  esp_ble_gap_ext_adv_params_t params = {};
  params.type = ESP_BLE_GAP_SET_EXT_ADV_PROP_NONCONN_NONSCANNABLE_UNDIRECTED;
  params.interval_min = 0x320;      // 800 * 0.625 ms = 500 ms
  params.interval_max = 0x320;
  params.channel_map = ADV_CHNL_ALL;
  params.own_addr_type = BLE_ADDR_TYPE_RANDOM;
  params.filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;
  params.tx_power = 127;            // no preference
  params.primary_phy = ESP_BLE_GAP_PHY_CODED;
  params.secondary_phy = ESP_BLE_GAP_PHY_CODED;
  params.sid = 0;
  params.scan_req_notif = false;

  advert.setAdvertisingParams(0, &params);
  advert.setAdvertisingData(0, sizeof(adv_data), adv_data);
  advert.setInstanceAddress(0, addr);
  advert.setDuration(0);            // advertise forever
  advert.start(1, 0);
  Serial.println("BLE 5 Coded PHY RID advertising started");
}

void loop() {
  delay(1000);
  adv_data[5]++;                    // new counter value once per second
  advert.setAdvertisingData(0, sizeof(adv_data), adv_data);
  Serial.printf("counter %u\n", adv_data[5]);
}