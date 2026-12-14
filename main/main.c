#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "wifi_rx.h"
#include <string.h>
#include <stdio.h>
#include "rid_parser.h"
#include "freertos/queue.h"
#include "ble_rx.h"
#include "drone_tracker.h"
#include "esp_timer.h"
#define RID_QUEUE_LEN     10
#define RID_TASK_STACK    4096   // bytes (ESP-IDF counts stack in bytes)
#define RID_TASK_PRIORITY 5
#define RID_TASK_WAIT_MS  1000   // max wait for a frame; then old drones are expired
static const char *TAG = "main";

// Build a fake beacon with one RID element and test the whole path
static void test_find_rid(QueueHandle_t queue)
{
    uint8_t frame[128] = {0};
    size_t pos = 0;

    frame[0] = 0x80;                 // beacon (rest of header stays 0)
    pos = 36;                        // elements start here

    frame[pos++] = 0x00;             // SSID element
    frame[pos++] = 4;
    memcpy(&frame[pos], "TEST", 4);
    pos += 4;

    frame[pos++] = 0xDD;             // RID element (vendor specific)
    frame[pos++] = 8 + 1 * 25;       // length for N = 1
    frame[pos++] = 0xFA;             // CID
    frame[pos++] = 0x0B;
    frame[pos++] = 0xBC;
    frame[pos++] = 0x0D;             // vendor type
    frame[pos++] = 0x07;             // message counter
    frame[pos++] = 0xF2;             // pack header: type 0xF, version 2
    frame[pos++] = 25;               // single message size
    frame[pos++] = 1;                // number of messages
    frame[pos++] = 0x02;             // Basic ID message
    frame[pos++] = 0x12;
    memcpy(&frame[pos], "TEST1234567890ABCDEF", 20);
    pos += 20 + 3;                   // ID + 3 reserved bytes (already 0)

    uint8_t counter;
    const uint8_t *pack;
    size_t pack_len;
    if (!wifi_rx_find_beacon_rid(frame, pos, &counter, &pack, &pack_len)) {
        ESP_LOGE(TAG, "RID not found");
        return;
    }
    ESP_LOGI(TAG, "RID found: counter %u, pack length %u",
             (unsigned)counter, (unsigned)pack_len);

    rid_raw_frame_t raw = {0};
    memcpy(raw.data, pack, pack_len);
    raw.len = pack_len;
    raw.msg_counter = counter;
    raw.transport = RID_TRANSPORT_WIFI_BEACON;

    // Test values, so we can check the log in rid_task
    const uint8_t test_mac[6] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF };
    memcpy(raw.src_mac, test_mac, sizeof(test_mac));
    raw.rssi = -65;
    raw.wifi_channel = 6;

    if (xQueueSend(queue, &raw, 0) != pdTRUE) {
        ESP_LOGE(TAG, "Test frame not sent");
    }
}

// Build a NAN frame with the library and test our NAN search
static void test_find_nan(QueueHandle_t queue)
{
    static ODID_UAS_Data uas;   // big struct, keep it off the stack
    odid_initUasData(&uas);
    uas.BasicID[0].UAType = ODID_UATYPE_HELICOPTER_OR_MULTIROTOR;
    uas.BasicID[0].IDType = ODID_IDTYPE_SERIAL_NUMBER;
    strncpy(uas.BasicID[0].UASID, "TEST-NAN-01", ODID_ID_SIZE);
    uas.BasicIDValid[0] = 1;

    const char test_mac[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66 };
    uint8_t frame[256];
    int frame_len = odid_wifi_build_message_pack_nan_action_frame(&uas, test_mac, 9,
                                                                  frame, sizeof(frame));
    if (frame_len < 0) {
        ESP_LOGE(TAG, "NAN test frame not built");
        return;
    }

    uint8_t counter;
    const uint8_t *pack;
    size_t pack_len;
    if (!wifi_rx_find_nan_rid(frame, frame_len, &counter, &pack, &pack_len)) {
        ESP_LOGE(TAG, "NAN RID not found");
        return;
    }
    ESP_LOGI(TAG, "NAN RID found: counter %u, pack length %u",
             (unsigned)counter, (unsigned)pack_len);

    rid_raw_frame_t raw = {0};
    memcpy(raw.data, pack, pack_len);
    raw.len = pack_len;
    raw.msg_counter = counter;
    memcpy(raw.src_mac, &frame[10], sizeof(raw.src_mac));   // transmitter MAC
    raw.transport = RID_TRANSPORT_WIFI_NAN;
    if (xQueueSend(queue, &raw, 0) != pdTRUE) {
        ESP_LOGE(TAG, "NAN test frame not sent");
    }
}
// Build BLE advertising data with one RID message and test our BLE search
static void test_find_ble(QueueHandle_t queue)
{
    uint8_t adv[40] = {0};
    size_t pos = 0;

    adv[pos++] = 0x02;           // first AD structure (flags) to test skipping
    adv[pos++] = 0x01;
    adv[pos++] = 0x06;

    adv[pos++] = 0x1E;           // RID AD structure: length 30 (table 14)
    adv[pos++] = 0x16;           // type: service data, 16-bit UUID
    adv[pos++] = 0xFA;           // UUID 0xFFFA, little endian
    adv[pos++] = 0xFF;
    adv[pos++] = 0x0D;           // app code: direct remote ID
    adv[pos++] = 0x05;           // message counter
    adv[pos++] = 0x02;           // Basic ID message
    adv[pos++] = 0x12;           // ID type 1 (serial number), UA type 2
    memcpy(&adv[pos], "TEST-BLE-01", 11);
    pos += 20 + 3;               // 20 B UAS ID + 3 reserved bytes (already 0)

    uint8_t counter;
    const uint8_t *msg;
    size_t msg_len;
    if (!ble_rx_find_rid(adv, pos, &counter, &msg, &msg_len)) {
        ESP_LOGE(TAG, "BLE RID not found");
        return;
    }
    ESP_LOGI(TAG, "BLE RID found: counter %u, message length %u",
             (unsigned)counter, (unsigned)msg_len);

    rid_raw_frame_t raw = {0};
    memcpy(raw.data, msg, msg_len);
    raw.len = msg_len;
    raw.msg_counter = counter;
    const uint8_t test_mac[6] = { 0x22, 0x33, 0x44, 0x55, 0x66, 0x77 };
    memcpy(raw.src_mac, test_mac, sizeof(test_mac));
    raw.transport = RID_TRANSPORT_BLE4_LEGACY;
    if (xQueueSend(queue, &raw, 0) != pdTRUE) {
        ESP_LOGE(TAG, "BLE test frame not sent");
    }
}

// Short name of the transport for the log
static const char *rid_transport_str(rid_transport_t transport)
{
    switch (transport) {
    case RID_TRANSPORT_BLE4_LEGACY: return "BLE 4";
    case RID_TRANSPORT_BLE5:        return "BLE 5";
    case RID_TRANSPORT_WIFI_BEACON: return "beacon";
    case RID_TRANSPORT_WIFI_NAN:    return "NAN";
    default:                        return "unknown";
    }
}

// Log a failed tracker check and return the result
static bool tracker_check(bool ok, const char *what)
{
    if (!ok) {
        ESP_LOGE(TAG, "Tracker test failed: %s", what);
    }
    return ok;
}

// Fill a test frame with MAC 02:00:00:00:00:<mac_last>
static void make_tracker_frame(rid_raw_frame_t *frame, uint8_t mac_last,
                               rid_transport_t transport, int64_t time_us)
{
    const uint8_t mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, mac_last};
    memset(frame, 0, sizeof(*frame));
    memcpy(frame->src_mac, mac, sizeof(mac));
    frame->transport = transport;
    frame->rssi = -50;
    frame->timestamp_us = time_us;
}

// Test of drone_tracker_update (step 2)
static void test_tracker_update(void)
{
    static rid_raw_frame_t frame;    // static: keep about 280 B off the stack
    uint32_t index = 0;
    bool ok = true;

    drone_tracker_init();

    // 1. Beacon from MAC ...:01 -> new record
    make_tracker_frame(&frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 1000);
    ok &= tracker_check(drone_tracker_update(&frame, &index) == DRONE_UPDATE_NEW, "1 new beacon");

    // 2. NAN from the same MAC -> same record, two transports
    make_tracker_frame(&frame, 0x01, RID_TRANSPORT_WIFI_NAN, 2000);
    ok &= tracker_check(drone_tracker_update(&frame, &index) == DRONE_UPDATE_EXISTING, "2 NAN same MAC");
    const drone_record_t *rec = drone_tracker_get(index);
    ok &= tracker_check(rec != NULL && rec->frame_count == 2 &&
                        rec->first_seen_us == 1000 && rec->last_seen_us == 2000 &&
                        rec->transport_mask == ((1 << RID_TRANSPORT_WIFI_BEACON) |
                                                (1 << RID_TRANSPORT_WIFI_NAN)), "2 record content");

    // 3. BLE 4 from another MAC -> second record
    make_tracker_frame(&frame, 0x02, RID_TRANSPORT_BLE4_LEGACY, 3000);
    ok &= tracker_check(drone_tracker_update(&frame, &index) == DRONE_UPDATE_NEW, "3 new BLE 4");

    // 4. MAC 00:00:00:00:00:00 must not match empty transport slots -> new record
    memset(&frame, 0, sizeof(frame));
    frame.transport = RID_TRANSPORT_BLE5;
    ok &= tracker_check(drone_tracker_update(&frame, &index) == DRONE_UPDATE_NEW, "4 zero MAC");
    ok &= tracker_check(drone_tracker_get_count() == 3, "4 count 3");

    // 5. Fill the table, then one more drone -> table full
    for (uint32_t i = 0; i < DRONE_TRACKER_MAX_DRONES - 3; i++) {
        make_tracker_frame(&frame, (uint8_t)(0x10 + i), RID_TRANSPORT_WIFI_BEACON, 4000);
        drone_tracker_update(&frame, NULL);
    }
    make_tracker_frame(&frame, 0xFF, RID_TRANSPORT_WIFI_BEACON, 5000);
        ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_NEW, "5 oldest anonymous replaced");
    ok &= tracker_check(drone_tracker_get_count() == DRONE_TRACKER_MAX_DRONES, "5 count 32");
    ok &= tracker_check(drone_tracker_get_table_full_count() == 0, "5 not counted as full");

    // 6. NULL frame
    ok &= tracker_check(drone_tracker_update(NULL, NULL) == DRONE_UPDATE_INVALID_ARG, "6 NULL frame");

    ESP_LOGI(TAG, "Tracker update test: %s", ok ? "PASSED" : "FAILED");
    drone_tracker_init();            // leave an empty table
}

// Test of the counter check in drone_tracker_update (step 3)
static void test_tracker_counter(void)
{
    static rid_raw_frame_t frame;    // static: keep about 280 B off the stack
    uint32_t index = 0;
    bool ok = true;

    drone_tracker_init();

    // 1. First beacon with counter 0 -> new record (0 is a valid counter)
    make_tracker_frame(&frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 1000);
    frame.msg_counter = 0;
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_NEW, "1 first counter 0");

    // 2. Same counter again -> duplicate, but last_seen and frame_count still change
    frame.timestamp_us = 2000;
    ok &= tracker_check(drone_tracker_update(&frame, &index) == DRONE_UPDATE_DUPLICATE, "2 same counter");
    const drone_record_t *rec = drone_tracker_get(index);
    ok &= tracker_check(rec != NULL && rec->frame_count == 2 && rec->last_seen_us == 2000, "2 record updated");

    // 3. Next counter -> new data
    frame.msg_counter = 1;
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_EXISTING, "3 counter 1");

    // 4. 0xFF -> 0 is new data, not "older" data
    frame.msg_counter = 0xFF;
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_EXISTING, "4 counter 0xFF");
    frame.msg_counter = 0x00;
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_EXISTING, "4 wrap to 0");

    // 5. NAN from the same MAC has its own slot -> not a duplicate of the beacon
    frame.transport = RID_TRANSPORT_WIFI_NAN;
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_EXISTING, "5 NAN own slot");

    // 6. BLE 4: each message type has its own counter
    make_tracker_frame(&frame, 0x02, RID_TRANSPORT_BLE4_LEGACY, 3000);
    frame.len = ODID_MESSAGE_SIZE;
    frame.msg_counter = 5;
    frame.data[0] = (ODID_MESSAGETYPE_LOCATION << 4) | 0x02;
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_NEW, "6 BLE 4 Location");
    frame.data[0] = (ODID_MESSAGETYPE_BASIC_ID << 4) | 0x02;
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_EXISTING, "6 BLE 4 Basic ID");
    frame.data[0] = (ODID_MESSAGETYPE_LOCATION << 4) | 0x02;
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_DUPLICATE, "6 Location again");

    // 7. BLE 4 with a type that has no slot (message pack) -> never a duplicate
    frame.data[0] = (ODID_MESSAGETYPE_PACKED << 4) | 0x02;
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_EXISTING, "7 no slot first");
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_EXISTING, "7 no slot again");

    ESP_LOGI(TAG, "Tracker counter test: %s", ok ? "PASSED" : "FAILED");
    drone_tracker_init();            // leave an empty table
}

// Test of drone_tracker_merge_data (step 4a)
static void test_tracker_merge_data(void)
{
    static rid_raw_frame_t frame;    // static: keep it off the stack
    static ODID_UAS_Data uas;        // about 1 KB
    uint32_t index = 0;
    bool ok = true;

    drone_tracker_init();
    make_tracker_frame(&frame, 0x01, RID_TRANSPORT_BLE4_LEGACY, 1000);
    drone_tracker_update(&frame, &index);
    const drone_record_t *rec = drone_tracker_get(index);

    // 1. Location only -> stored, no Basic ID yet
    odid_initUasData(&uas);
    uas.LocationValid = 1;
    uas.Location.Latitude = 49.8;
    ok &= tracker_check(drone_tracker_merge_data(index, &uas), "1 merge returns true");
    ok &= tracker_check(rec->uas.LocationValid && rec->uas.Location.Latitude == 49.8 &&
                        !rec->uas.BasicIDValid[0], "1 location stored");

    // 2. Serial number (parser puts it into BasicID[0]) -> location stays
    odid_initUasData(&uas);
    uas.BasicIDValid[0] = 1;
    uas.BasicID[0].IDType = ODID_IDTYPE_SERIAL_NUMBER;
    strcpy(uas.BasicID[0].UASID, "SERIAL-1");
    drone_tracker_merge_data(index, &uas);
    ok &= tracker_check(rec->uas.BasicIDValid[0] && strcmp(rec->uas.BasicID[0].UASID, "SERIAL-1") == 0 &&
                        rec->uas.LocationValid, "2 serial stored, location kept");

    // 3. CAA registration ID, also in BasicID[0] of the input -> second slot of the record
    odid_initUasData(&uas);
    uas.BasicIDValid[0] = 1;
    uas.BasicID[0].IDType = ODID_IDTYPE_CAA_REGISTRATION_ID;
    strcpy(uas.BasicID[0].UASID, "CZE-REG-1");
    drone_tracker_merge_data(index, &uas);
    ok &= tracker_check(rec->uas.BasicIDValid[1] &&
                        rec->uas.BasicID[1].IDType == ODID_IDTYPE_CAA_REGISTRATION_ID &&
                        strcmp(rec->uas.BasicID[1].UASID, "CZE-REG-1") == 0 &&
                        strcmp(rec->uas.BasicID[0].UASID, "SERIAL-1") == 0, "3 CAA in second slot");

    // 4. Same ID type with a new value -> overwrite, CAA stays
    odid_initUasData(&uas);
    uas.BasicIDValid[0] = 1;
    uas.BasicID[0].IDType = ODID_IDTYPE_SERIAL_NUMBER;
    strcpy(uas.BasicID[0].UASID, "SERIAL-2");
    drone_tracker_merge_data(index, &uas);
    ok &= tracker_check(strcmp(rec->uas.BasicID[0].UASID, "SERIAL-2") == 0 &&
                        strcmp(rec->uas.BasicID[1].UASID, "CZE-REG-1") == 0, "4 serial overwritten");

    // 5. System message -> stored
    odid_initUasData(&uas);
    uas.SystemValid = 1;
    uas.System.OperatorLatitude = 49.7;
    drone_tracker_merge_data(index, &uas);
    ok &= tracker_check(rec->uas.SystemValid && rec->uas.System.OperatorLatitude == 49.7, "5 system stored");

    // 6. Wrong arguments
    ok &= tracker_check(!drone_tracker_merge_data(index, NULL), "6 NULL uas");
    ok &= tracker_check(!drone_tracker_merge_data(DRONE_TRACKER_MAX_DRONES, &uas), "6 index too big");
    ok &= tracker_check(!drone_tracker_merge_data(index + 1, &uas), "6 free record");

    ESP_LOGI(TAG, "Tracker merge data test: %s", ok ? "PASSED" : "FAILED");
    drone_tracker_init();            // leave an empty table
}

// Data with one Basic ID in BasicID[0], as the parser gives it
static void make_basic_id(ODID_UAS_Data *uas, ODID_idtype_t type, const char *id)
{
    odid_initUasData(uas);
    uas->BasicIDValid[0] = 1;
    uas->BasicID[0].IDType = type;
    strncpy(uas->BasicID[0].UASID, id, ODID_ID_SIZE);
}

// Test of merging two records of the same drone (step 4b)
static void test_tracker_merge_records(void)
{
    static rid_raw_frame_t frame;    // static: keep it off the stack
    static ODID_UAS_Data uas;
    uint32_t wifi = 0, ble = 0, idx = 0;
    bool ok = true;

    drone_tracker_init();

    // 1. Wi-Fi beacon from MAC ...:01 with serial SN-1 and an older location
    make_tracker_frame(&frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 1000);
    drone_tracker_update(&frame, &wifi);
    make_basic_id(&uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-1");
    uas.LocationValid = 1;
    uas.Location.Latitude = 50.0;
    drone_tracker_merge_data(wifi, &uas);

    // 2. BLE 4 from MAC ...:02 with a newer location, no Basic ID yet -> second record
    make_tracker_frame(&frame, 0x02, RID_TRANSPORT_BLE4_LEGACY, 2000);
    drone_tracker_update(&frame, &ble);
    odid_initUasData(&uas);
    uas.LocationValid = 1;
    uas.Location.Latitude = 49.0;
    drone_tracker_merge_data(ble, &uas);
    ok &= tracker_check(drone_tracker_get_count() == 2, "2 two records");

    // 3. BLE 4 Basic ID with the same serial -> Wi-Fi record merged into the BLE record
    frame.timestamp_us = 3000;
    drone_tracker_update(&frame, &ble);
    make_basic_id(&uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-1");
    drone_tracker_merge_data(ble, &uas);
    const drone_record_t *rec = drone_tracker_get(ble);
    ok &= tracker_check(drone_tracker_get_count() == 1, "3 one record");
    ok &= tracker_check(rec != NULL && rec->transport_mask ==
                        ((1 << RID_TRANSPORT_WIFI_BEACON) | (1 << RID_TRANSPORT_BLE4_LEGACY)),
                        "3 both transports");
    ok &= tracker_check(rec != NULL && rec->uas.Location.Latitude == 49.0, "3 newer location kept");
    ok &= tracker_check(rec != NULL && rec->first_seen_us == 1000 && rec->last_seen_us == 3000 &&
                        rec->frame_count == 3, "3 times and frame count");

    // 4. Next beacon from MAC ...:01 finds the merged record
    make_tracker_frame(&frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 4000);
    drone_tracker_update(&frame, &idx);
    ok &= tracker_check(idx == ble && drone_tracker_get_count() == 1, "4 beacon finds merged record");

    // 5. Empty serial numbers (all zeros) must never be merged
    make_basic_id(&uas, ODID_IDTYPE_SERIAL_NUMBER, "");
    make_tracker_frame(&frame, 0x03, RID_TRANSPORT_WIFI_BEACON, 5000);
    drone_tracker_update(&frame, &idx);
    drone_tracker_merge_data(idx, &uas);
    make_tracker_frame(&frame, 0x04, RID_TRANSPORT_BLE5, 5000);
    drone_tracker_update(&frame, &idx);
    drone_tracker_merge_data(idx, &uas);
    ok &= tracker_check(drone_tracker_get_count() == 3, "5 empty IDs not merged");

    // 6. CAA ID in slot 1 of one record and in slot 0 of the other -> merged
    make_tracker_frame(&frame, 0x05, RID_TRANSPORT_WIFI_NAN, 6000);
    drone_tracker_update(&frame, &idx);
    make_basic_id(&uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-6");
    drone_tracker_merge_data(idx, &uas);          // serial -> slot 0
    make_basic_id(&uas, ODID_IDTYPE_CAA_REGISTRATION_ID, "REG-6");
    drone_tracker_merge_data(idx, &uas);          // CAA -> slot 1
    make_tracker_frame(&frame, 0x06, RID_TRANSPORT_BLE5, 7000);
    drone_tracker_update(&frame, &idx);
    drone_tracker_merge_data(idx, &uas);          // only CAA -> slot 0 of this record
    ok &= tracker_check(drone_tracker_get_count() == 4, "6 CAA in other slot merged");
        rec = drone_tracker_get(idx);
    ok &= tracker_check(rec != NULL && rec->uas.BasicIDValid[0] && rec->uas.BasicIDValid[1] &&
                        rec->uas.BasicID[1].IDType == ODID_IDTYPE_SERIAL_NUMBER &&
                        strcmp(rec->uas.BasicID[1].UASID, "SN-6") == 0, "6 serial moved to slot 1");

    // 7. BLE address changed (same transport, new MAC) -> the newer MAC stays
    make_tracker_frame(&frame, 0x07, RID_TRANSPORT_BLE4_LEGACY, 8000);
    drone_tracker_update(&frame, &idx);
    make_basic_id(&uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-7");
    drone_tracker_merge_data(idx, &uas);          // old address ...:07 with SN-7
    make_tracker_frame(&frame, 0x08, RID_TRANSPORT_BLE4_LEGACY, 9000);
    drone_tracker_update(&frame, &ble);
    drone_tracker_merge_data(ble, &uas);          // new address ...:08, same SN-7 -> merged
    rec = drone_tracker_get(ble);
    ok &= tracker_check(drone_tracker_get_count() == 5, "7 one record after address change");
    ok &= tracker_check(rec != NULL && rec->mac[RID_TRANSPORT_BLE4_LEGACY][5] == 0x08, "7 newer MAC kept");
    make_tracker_frame(&frame, 0x08, RID_TRANSPORT_BLE4_LEGACY, 10000);
    drone_tracker_update(&frame, &idx);
    ok &= tracker_check(idx == ble, "7 next frame finds the record");
    ESP_LOGI(TAG, "Tracker merge records test: %s", ok ? "PASSED" : "FAILED");
    drone_tracker_init();            // leave an empty table
}

// Test of expiry and the full table rules (step 5)
static void test_tracker_expire(void)
{
    static rid_raw_frame_t frame;    // static: keep it off the stack
    static ODID_UAS_Data uas;
    char id[ODID_ID_SIZE + 1];
    uint32_t idx = 0;
    bool ok = true;
    const int64_t S = 1000000;       // one second in microseconds

    drone_tracker_init();

    // 1. A: anonymous, seen at 1 s. B: serial SN-B, seen at 30 s
    make_tracker_frame(&frame, 0x0A, RID_TRANSPORT_WIFI_BEACON, 1 * S);
    drone_tracker_update(&frame, &idx);
    make_tracker_frame(&frame, 0x0B, RID_TRANSPORT_BLE5, 30 * S);
    drone_tracker_update(&frame, &idx);
    make_basic_id(&uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-B");
    drone_tracker_merge_data(idx, &uas);
    ok &= tracker_check(drone_tracker_has_uas_id(drone_tracker_get(idx)), "1 B has UAS ID");
    ok &= tracker_check(!drone_tracker_has_uas_id(NULL), "1 NULL has no UAS ID");

    // 2. At 60 s A is 59 s old -> nothing expires (default timeout 60 s)
    ok &= tracker_check(drone_tracker_expire(60 * S) == 0 && drone_tracker_get_count() == 2, "2 nothing expired");

    // 3. At 61 s A is 60 s old -> expires, B (31 s) stays
    ok &= tracker_check(drone_tracker_expire(61 * S) == 1 && drone_tracker_get_count() == 1, "3 A expired");

    // 4. Time before last_seen (wrong order) -> nothing is removed
    ok &= tracker_check(drone_tracker_expire(0) == 0 && drone_tracker_get_count() == 1, "4 older time");

    // 5. Timeout 10 s -> at 41 s B is 11 s old and expires
    drone_tracker_set_timeout(10 * S);
    ok &= tracker_check(drone_tracker_expire(41 * S) == 1 && drone_tracker_get_count() == 0, "5 short timeout");
    drone_tracker_set_timeout(DRONE_TRACKER_DEFAULT_TIMEOUT_US);

    // 6. Full table: 1 anonymous + 31 drones with UAS ID -> new drone replaces the anonymous one
    make_tracker_frame(&frame, 0x00, RID_TRANSPORT_WIFI_BEACON, 100 * S);
    drone_tracker_update(&frame, NULL);
    for (uint32_t i = 1; i < DRONE_TRACKER_MAX_DRONES; i++) {
        make_tracker_frame(&frame, (uint8_t)i, RID_TRANSPORT_WIFI_BEACON, 101 * S);
        drone_tracker_update(&frame, &idx);
        snprintf(id, sizeof(id), "SN-%02u", (unsigned)i);
        make_basic_id(&uas, ODID_IDTYPE_SERIAL_NUMBER, id);
        drone_tracker_merge_data(idx, &uas);
    }
    make_tracker_frame(&frame, 0xE0, RID_TRANSPORT_WIFI_BEACON, 102 * S);
    ok &= tracker_check(drone_tracker_update(&frame, &idx) == DRONE_UPDATE_NEW, "6 anonymous replaced");
    ok &= tracker_check(drone_tracker_get_count() == DRONE_TRACKER_MAX_DRONES &&
                        drone_tracker_get_table_full_count() == 0, "6 count 32, not full");

    // 7. The new drone gets a UAS ID -> all 32 have one -> the next new drone is dropped
    make_basic_id(&uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-E0");
    drone_tracker_merge_data(idx, &uas);
    make_tracker_frame(&frame, 0xE1, RID_TRANSPORT_WIFI_BEACON, 103 * S);
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_TABLE_FULL &&
                        drone_tracker_get_table_full_count() == 1, "7 drones with UAS ID kept");

    // 8. 61 s later all old records are expired -> the new drone gets a record
    make_tracker_frame(&frame, 0xE2, RID_TRANSPORT_WIFI_BEACON, 164 * S);
    ok &= tracker_check(drone_tracker_update(&frame, NULL) == DRONE_UPDATE_NEW &&
                        drone_tracker_get_count() == 1, "8 expired records freed");

    ESP_LOGI(TAG, "Tracker expire test: %s", ok ? "PASSED" : "FAILED");
    drone_tracker_init();            // leave an empty table
}
static void rid_task(void *arg)
{
    QueueHandle_t queue = (QueueHandle_t)arg;
    rid_raw_frame_t frame;
    static ODID_UAS_Data uas;   // big struct, keep it off the stack

       uint32_t index = 0;

    while (1) {
        // Wait at most RID_TASK_WAIT_MS, so old drones expire also when nothing is received
        if (xQueueReceive(queue, &frame, pdMS_TO_TICKS(RID_TASK_WAIT_MS)) == pdTRUE) {
            drone_update_status_t upd = drone_tracker_update(&frame, &index);

            // Only new data is parsed; a duplicate (same counter) carries the same data
            if (upd == DRONE_UPDATE_NEW || upd == DRONE_UPDATE_EXISTING) {
                rid_parse_status_t status = rid_parser_parse(&frame, &uas);
                if (status == RID_PARSE_OK) {
                    drone_tracker_merge_data(index, &uas);
                }

                ESP_LOGI(TAG, "RID frame (%s): ch %u, RSSI %d, counter %u, "
                         "MAC %02X:%02X:%02X:%02X:%02X:%02X, status %s",
                         rid_transport_str(frame.transport),
                         (unsigned)frame.wifi_channel, frame.rssi, (unsigned)frame.msg_counter,
                         frame.src_mac[0], frame.src_mac[1], frame.src_mac[2],
                         frame.src_mac[3], frame.src_mac[4], frame.src_mac[5],
                         rid_parser_status_str(status));
                if (status == RID_PARSE_OK && uas.BasicIDValid[0]) {
                    ESP_LOGI(TAG, "UAS ID: %s", uas.BasicID[0].UASID);
                }
            }
        }

        // Runs after every frame and after every timeout
        drone_tracker_expire(esp_timer_get_time());
    }
}

void app_main(void)
{
    // Wi-Fi needs NVS (it stores radio calibration data there)
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    // Wi-Fi driver sends its events to the default event loop
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    QueueHandle_t queue = xQueueCreate(RID_QUEUE_LEN, sizeof(rid_raw_frame_t));
    if (queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queue");
        return;
    }
        drone_tracker_init();
        test_tracker_update();
        test_tracker_counter();
        test_tracker_merge_data();
        test_tracker_merge_records();
        test_tracker_expire();
        if (xTaskCreate(rid_task, "rid_task", RID_TASK_STACK, queue, RID_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Failed to create rid_task");
        return;
    }

    ble_rx_start(queue);

  //wifi_rx_start(6, queue);  // listen on channel 6
 // wifi_rx_start_channel_hop();
    test_find_rid(queue);  // send a test frame to the queue
    test_find_nan(queue);
    test_find_ble(queue);
    while (1) {
        ESP_LOGI(TAG, "Beacons received: %lu", (unsigned long)wifi_rx_get_beacon_count());
        ESP_LOGI(TAG, "Action frames received: %lu", (unsigned long)wifi_rx_get_action_count());
        ESP_LOGI(TAG, "RID frames dropped: %lu", (unsigned long)wifi_rx_get_dropped_count());
        ESP_LOGI(TAG, "BLE adv reports: %lu", (unsigned long)ble_rx_get_adv_count());
        ESP_LOGI(TAG, "BLE Coded PHY reports: %lu", (unsigned long)ble_rx_get_coded_count());
        ESP_LOGI(TAG, "BLE RID frames dropped: %lu", (unsigned long)ble_rx_get_dropped_count());
        ESP_LOGI(TAG, "Drones: %lu, table full: %lu",
                 (unsigned long)drone_tracker_get_count(),
                 (unsigned long)drone_tracker_get_table_full_count());
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}