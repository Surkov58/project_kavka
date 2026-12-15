// Unit tests of drone_tracker (Unity)
#include <string.h>
#include "unity.h"
#include "drone_tracker.h"
#include <stdio.h>

static rid_raw_frame_t s_frame;     // static: keep it off the task stack

// Fill a test frame with MAC 02:00:00:00:00:<mac_last>
static void make_frame(rid_raw_frame_t *frame, uint8_t mac_last,
                       rid_transport_t transport, int64_t time_us)
{
    const uint8_t mac[6] = {0x02, 0x00, 0x00, 0x00, 0x00, mac_last};
    memset(frame, 0, sizeof(*frame));
    memcpy(frame->src_mac, mac, sizeof(mac));
    frame->transport = transport;
    frame->rssi = -50;
    frame->timestamp_us = time_us;
}

TEST_CASE("new record, then same MAC on another transport", "[drone_tracker]")
{
    uint32_t index = 0;
    drone_tracker_init();

    make_frame(&s_frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 1000);
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, &index));

    make_frame(&s_frame, 0x01, RID_TRANSPORT_WIFI_NAN, 2000);
    TEST_ASSERT_EQUAL(DRONE_UPDATE_EXISTING, drone_tracker_update(&s_frame, &index));

    const drone_record_t *rec = drone_tracker_get(index);
    TEST_ASSERT_NOT_NULL(rec);
    TEST_ASSERT_EQUAL_UINT32(2, rec->frame_count);
    TEST_ASSERT_TRUE(rec->first_seen_us == 1000);
    TEST_ASSERT_TRUE(rec->last_seen_us == 2000);
    TEST_ASSERT_EQUAL_HEX8((1 << RID_TRANSPORT_WIFI_BEACON) | (1 << RID_TRANSPORT_WIFI_NAN),
                           rec->transport_mask);
}

TEST_CASE("zero MAC does not match empty transport slots", "[drone_tracker]")
{
    drone_tracker_init();
    make_frame(&s_frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 1000);
    drone_tracker_update(&s_frame, NULL);
    make_frame(&s_frame, 0x02, RID_TRANSPORT_BLE4_LEGACY, 2000);
    drone_tracker_update(&s_frame, NULL);

    memset(&s_frame, 0, sizeof(s_frame));           // MAC 00:00:00:00:00:00
    s_frame.transport = RID_TRANSPORT_BLE5;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, NULL));
    TEST_ASSERT_EQUAL_UINT32(3, drone_tracker_get_count());
}

TEST_CASE("full table of anonymous drones reuses the oldest record", "[drone_tracker]")
{
    drone_tracker_init();
    for (uint32_t i = 0; i < DRONE_TRACKER_MAX_DRONES; i++) {
        make_frame(&s_frame, (uint8_t)(0x10 + i), RID_TRANSPORT_WIFI_BEACON, 1000 + i);
        drone_tracker_update(&s_frame, NULL);
    }
    make_frame(&s_frame, 0xFF, RID_TRANSPORT_WIFI_BEACON, 5000);
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, NULL));
    TEST_ASSERT_EQUAL_UINT32(DRONE_TRACKER_MAX_DRONES, drone_tracker_get_count());
    TEST_ASSERT_EQUAL_UINT32(0, drone_tracker_get_table_full_count());
}

TEST_CASE("NULL frame is rejected", "[drone_tracker]")
{
    drone_tracker_init();
    TEST_ASSERT_EQUAL(DRONE_UPDATE_INVALID_ARG, drone_tracker_update(NULL, NULL));
}

static ODID_UAS_Data s_uas;         // about 1 KB, keep it off the stack

// Data with one Basic ID in BasicID[0], as the parser gives it
static void make_basic_id(ODID_UAS_Data *uas, ODID_idtype_t type, const char *id)
{
    odid_initUasData(uas);
    uas->BasicIDValid[0] = 1;
    uas->BasicID[0].IDType = type;
    strncpy(uas->BasicID[0].UASID, id, ODID_ID_SIZE);
}

/* ---------- Step 3: counter check ---------- */

TEST_CASE("counter 0 is new data, the same counter is a duplicate", "[drone_tracker]")
{
    uint32_t index = 0;
    drone_tracker_init();
    make_frame(&s_frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 1000);
    s_frame.msg_counter = 0;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, NULL));

    s_frame.timestamp_us = 2000;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_DUPLICATE, drone_tracker_update(&s_frame, &index));
    const drone_record_t *rec = drone_tracker_get(index);
    TEST_ASSERT_NOT_NULL(rec);
    TEST_ASSERT_EQUAL_UINT32(2, rec->frame_count);     // a duplicate still counts
    TEST_ASSERT_TRUE(rec->last_seen_us == 2000);       // and updates the time
}

TEST_CASE("counter 0xFF -> 0 is new data", "[drone_tracker]")
{
    drone_tracker_init();
    make_frame(&s_frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 1000);
    s_frame.msg_counter = 0xFF;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, NULL));
    s_frame.msg_counter = 0x00;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_EXISTING, drone_tracker_update(&s_frame, NULL));
}

TEST_CASE("NAN from the same MAC has its own counter slot", "[drone_tracker]")
{
    drone_tracker_init();
    make_frame(&s_frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 1000);
    s_frame.msg_counter = 7;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, NULL));
    s_frame.transport = RID_TRANSPORT_WIFI_NAN;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_EXISTING, drone_tracker_update(&s_frame, NULL));
}

TEST_CASE("BLE 4 message types have their own counters", "[drone_tracker]")
{
    drone_tracker_init();
    make_frame(&s_frame, 0x02, RID_TRANSPORT_BLE4_LEGACY, 3000);
    s_frame.len = ODID_MESSAGE_SIZE;
    s_frame.msg_counter = 5;
    s_frame.data[0] = (ODID_MESSAGETYPE_LOCATION << 4) | 0x02;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, NULL));
    s_frame.data[0] = (ODID_MESSAGETYPE_BASIC_ID << 4) | 0x02;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_EXISTING, drone_tracker_update(&s_frame, NULL));
    s_frame.data[0] = (ODID_MESSAGETYPE_LOCATION << 4) | 0x02;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_DUPLICATE, drone_tracker_update(&s_frame, NULL));
}

TEST_CASE("BLE 4 type without a counter slot is never a duplicate", "[drone_tracker]")
{
    drone_tracker_init();
    make_frame(&s_frame, 0x02, RID_TRANSPORT_BLE4_LEGACY, 3000);
    s_frame.len = ODID_MESSAGE_SIZE;
    s_frame.data[0] = (ODID_MESSAGETYPE_PACKED << 4) | 0x02;
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, NULL));
    TEST_ASSERT_EQUAL(DRONE_UPDATE_EXISTING, drone_tracker_update(&s_frame, NULL));
}

/* ---------- Step 4a: merge of messages into a record ---------- */

TEST_CASE("merge: location, serial number and CAA ID by ID type", "[drone_tracker]")
{
    uint32_t index = 0;
    drone_tracker_init();
    make_frame(&s_frame, 0x01, RID_TRANSPORT_BLE4_LEGACY, 1000);
    drone_tracker_update(&s_frame, &index);
    const drone_record_t *rec = drone_tracker_get(index);
    TEST_ASSERT_NOT_NULL(rec);

    // Location only
    odid_initUasData(&s_uas);
    s_uas.LocationValid = 1;
    s_uas.Location.Latitude = 49.8;
    TEST_ASSERT_TRUE(drone_tracker_merge_data(index, &s_uas));
    TEST_ASSERT_TRUE(rec->uas.LocationValid);
    TEST_ASSERT_TRUE(rec->uas.Location.Latitude == 49.8);
    TEST_ASSERT_FALSE(rec->uas.BasicIDValid[0]);

    // Serial number -> slot 0, location stays
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "SERIAL-1");
    drone_tracker_merge_data(index, &s_uas);
    TEST_ASSERT_TRUE(rec->uas.BasicIDValid[0]);
    TEST_ASSERT_EQUAL_STRING("SERIAL-1", rec->uas.BasicID[0].UASID);
    TEST_ASSERT_TRUE(rec->uas.LocationValid);

    // CAA ID (also in BasicID[0] of the input) -> slot 1
    make_basic_id(&s_uas, ODID_IDTYPE_CAA_REGISTRATION_ID, "CZE-REG-1");
    drone_tracker_merge_data(index, &s_uas);
    TEST_ASSERT_TRUE(rec->uas.BasicIDValid[1]);
    TEST_ASSERT_EQUAL(ODID_IDTYPE_CAA_REGISTRATION_ID, rec->uas.BasicID[1].IDType);
    TEST_ASSERT_EQUAL_STRING("CZE-REG-1", rec->uas.BasicID[1].UASID);
    TEST_ASSERT_EQUAL_STRING("SERIAL-1", rec->uas.BasicID[0].UASID);

    // Same ID type with a new value -> overwrite, CAA stays
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "SERIAL-2");
    drone_tracker_merge_data(index, &s_uas);
    TEST_ASSERT_EQUAL_STRING("SERIAL-2", rec->uas.BasicID[0].UASID);
    TEST_ASSERT_EQUAL_STRING("CZE-REG-1", rec->uas.BasicID[1].UASID);
}

TEST_CASE("merge: system message", "[drone_tracker]")
{
    uint32_t index = 0;
    drone_tracker_init();
    make_frame(&s_frame, 0x01, RID_TRANSPORT_BLE5, 1000);
    drone_tracker_update(&s_frame, &index);
    odid_initUasData(&s_uas);
    s_uas.SystemValid = 1;
    s_uas.System.OperatorLatitude = 49.7;
    drone_tracker_merge_data(index, &s_uas);
    const drone_record_t *rec = drone_tracker_get(index);
    TEST_ASSERT_NOT_NULL(rec);
    TEST_ASSERT_TRUE(rec->uas.SystemValid);
    TEST_ASSERT_TRUE(rec->uas.System.OperatorLatitude == 49.7);
}

TEST_CASE("merge: wrong arguments are rejected", "[drone_tracker]")
{
    uint32_t index = 0;
    drone_tracker_init();
    make_frame(&s_frame, 0x01, RID_TRANSPORT_BLE5, 1000);
    drone_tracker_update(&s_frame, &index);
    odid_initUasData(&s_uas);
    TEST_ASSERT_FALSE(drone_tracker_merge_data(index, NULL));
    TEST_ASSERT_FALSE(drone_tracker_merge_data(DRONE_TRACKER_MAX_DRONES, &s_uas));
    TEST_ASSERT_FALSE(drone_tracker_merge_data(index + 1, &s_uas));    // free record
}

/* ---------- Step 4b: merge of two records with the same UAS ID ---------- */

TEST_CASE("Wi-Fi and BLE records of one drone are merged", "[drone_tracker]")
{
    uint32_t wifi = 0, ble = 0, idx = 0;
    drone_tracker_init();

    // Wi-Fi beacon with serial SN-1 and an older location
    make_frame(&s_frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 1000);
    drone_tracker_update(&s_frame, &wifi);
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-1");
    s_uas.LocationValid = 1;
    s_uas.Location.Latitude = 50.0;
    drone_tracker_merge_data(wifi, &s_uas);

    // BLE 4 with a newer location, no Basic ID yet -> second record
    make_frame(&s_frame, 0x02, RID_TRANSPORT_BLE4_LEGACY, 2000);
    drone_tracker_update(&s_frame, &ble);
    odid_initUasData(&s_uas);
    s_uas.LocationValid = 1;
    s_uas.Location.Latitude = 49.0;
    drone_tracker_merge_data(ble, &s_uas);
    TEST_ASSERT_EQUAL_UINT32(2, drone_tracker_get_count());

    // BLE 4 Basic ID with the same serial -> one record
    s_frame.timestamp_us = 3000;
    drone_tracker_update(&s_frame, &ble);
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-1");
    drone_tracker_merge_data(ble, &s_uas);
    const drone_record_t *rec = drone_tracker_get(ble);
    TEST_ASSERT_EQUAL_UINT32(1, drone_tracker_get_count());
    TEST_ASSERT_NOT_NULL(rec);
    TEST_ASSERT_EQUAL_HEX8((1 << RID_TRANSPORT_WIFI_BEACON) | (1 << RID_TRANSPORT_BLE4_LEGACY),
                           rec->transport_mask);
    TEST_ASSERT_TRUE(rec->uas.Location.Latitude == 49.0);    // newer location kept
    TEST_ASSERT_TRUE(rec->first_seen_us == 1000);
    TEST_ASSERT_TRUE(rec->last_seen_us == 3000);
    TEST_ASSERT_EQUAL_UINT32(3, rec->frame_count);

    // Next beacon from the Wi-Fi MAC finds the merged record
    make_frame(&s_frame, 0x01, RID_TRANSPORT_WIFI_BEACON, 4000);
    drone_tracker_update(&s_frame, &idx);
    TEST_ASSERT_EQUAL_UINT32(ble, idx);
    TEST_ASSERT_EQUAL_UINT32(1, drone_tracker_get_count());
}

TEST_CASE("empty UAS IDs are never merged", "[drone_tracker]")
{
    uint32_t idx = 0;
    drone_tracker_init();
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "");
    make_frame(&s_frame, 0x03, RID_TRANSPORT_WIFI_BEACON, 5000);
    drone_tracker_update(&s_frame, &idx);
    drone_tracker_merge_data(idx, &s_uas);
    make_frame(&s_frame, 0x04, RID_TRANSPORT_BLE5, 5000);
    drone_tracker_update(&s_frame, &idx);
    drone_tracker_merge_data(idx, &s_uas);
    TEST_ASSERT_EQUAL_UINT32(2, drone_tracker_get_count());
}

TEST_CASE("CAA ID in different slots matches, serial number moves over", "[drone_tracker]")
{
    uint32_t idx = 0;
    drone_tracker_init();
    make_frame(&s_frame, 0x05, RID_TRANSPORT_WIFI_NAN, 6000);
    drone_tracker_update(&s_frame, &idx);
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-6");
    drone_tracker_merge_data(idx, &s_uas);              // serial -> slot 0
    make_basic_id(&s_uas, ODID_IDTYPE_CAA_REGISTRATION_ID, "REG-6");
    drone_tracker_merge_data(idx, &s_uas);              // CAA -> slot 1

    make_frame(&s_frame, 0x06, RID_TRANSPORT_BLE5, 7000);
    drone_tracker_update(&s_frame, &idx);
    drone_tracker_merge_data(idx, &s_uas);              // only CAA -> slot 0 here
    TEST_ASSERT_EQUAL_UINT32(1, drone_tracker_get_count());

    const drone_record_t *rec = drone_tracker_get(idx);
    TEST_ASSERT_NOT_NULL(rec);
    TEST_ASSERT_TRUE(rec->uas.BasicIDValid[0] && rec->uas.BasicIDValid[1]);
    TEST_ASSERT_EQUAL(ODID_IDTYPE_SERIAL_NUMBER, rec->uas.BasicID[1].IDType);
    TEST_ASSERT_EQUAL_STRING("SN-6", rec->uas.BasicID[1].UASID);
}

TEST_CASE("new BLE address: after the merge the newer MAC stays", "[drone_tracker]")
{
    uint32_t idx = 0, ble = 0;
    drone_tracker_init();
    make_frame(&s_frame, 0x07, RID_TRANSPORT_BLE4_LEGACY, 8000);
    drone_tracker_update(&s_frame, &idx);
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-7");
    drone_tracker_merge_data(idx, &s_uas);              // old address ...:07

    make_frame(&s_frame, 0x08, RID_TRANSPORT_BLE4_LEGACY, 9000);
    drone_tracker_update(&s_frame, &ble);
    drone_tracker_merge_data(ble, &s_uas);              // new address ...:08, same SN-7
    const drone_record_t *rec = drone_tracker_get(ble);
    TEST_ASSERT_EQUAL_UINT32(1, drone_tracker_get_count());
    TEST_ASSERT_NOT_NULL(rec);
    TEST_ASSERT_EQUAL_HEX8(0x08, rec->mac[RID_TRANSPORT_BLE4_LEGACY][5]);

    make_frame(&s_frame, 0x08, RID_TRANSPORT_BLE4_LEGACY, 10000);
    drone_tracker_update(&s_frame, &idx);
    TEST_ASSERT_EQUAL_UINT32(ble, idx);
}

/* ---------- Step 5: expiry and the full table ---------- */

#define S 1000000LL                  // one second in microseconds

TEST_CASE("drones expire after the timeout", "[drone_tracker]")
{
    uint32_t idx = 0;
    drone_tracker_init();

    // A: anonymous, seen at 1 s. B: serial SN-B, seen at 30 s
    make_frame(&s_frame, 0x0A, RID_TRANSPORT_WIFI_BEACON, 1 * S);
    drone_tracker_update(&s_frame, &idx);
    make_frame(&s_frame, 0x0B, RID_TRANSPORT_BLE5, 30 * S);
    drone_tracker_update(&s_frame, &idx);
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-B");
    drone_tracker_merge_data(idx, &s_uas);
    TEST_ASSERT_TRUE(drone_tracker_has_uas_id(drone_tracker_get(idx)));
    TEST_ASSERT_FALSE(drone_tracker_has_uas_id(NULL));

    TEST_ASSERT_EQUAL_UINT32(0, drone_tracker_expire(60 * S));   // A is 59 s old
    TEST_ASSERT_EQUAL_UINT32(1, drone_tracker_expire(61 * S));   // A is 60 s old -> out
    TEST_ASSERT_EQUAL_UINT32(1, drone_tracker_get_count());
    TEST_ASSERT_EQUAL_UINT32(0, drone_tracker_expire(0));        // older time removes nothing

    drone_tracker_set_timeout(10 * S);
    TEST_ASSERT_EQUAL_UINT32(1, drone_tracker_expire(41 * S));   // B is 11 s old -> out
    TEST_ASSERT_EQUAL_UINT32(0, drone_tracker_get_count());
    drone_tracker_set_timeout(DRONE_TRACKER_DEFAULT_TIMEOUT_US);
}

TEST_CASE("full table: anonymous replaced, drones with UAS ID kept", "[drone_tracker]")
{
    uint32_t idx = 0;
    char id[ODID_ID_SIZE + 1];
    drone_tracker_init();

    // 1 anonymous record + 31 drones with UAS ID
    make_frame(&s_frame, 0x00, RID_TRANSPORT_WIFI_BEACON, 100 * S);
    drone_tracker_update(&s_frame, NULL);
    for (uint32_t i = 1; i < DRONE_TRACKER_MAX_DRONES; i++) {
        make_frame(&s_frame, (uint8_t)i, RID_TRANSPORT_WIFI_BEACON, 101 * S);
        drone_tracker_update(&s_frame, &idx);
        snprintf(id, sizeof(id), "SN-%02u", (unsigned)i);
        make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, id);
        drone_tracker_merge_data(idx, &s_uas);
    }

    // New drone replaces the anonymous record
    make_frame(&s_frame, 0xE0, RID_TRANSPORT_WIFI_BEACON, 102 * S);
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, &idx));
    TEST_ASSERT_EQUAL_UINT32(DRONE_TRACKER_MAX_DRONES, drone_tracker_get_count());
    TEST_ASSERT_EQUAL_UINT32(0, drone_tracker_get_table_full_count());

    // It gets a UAS ID -> all 32 have one -> the next new drone is dropped
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-E0");
    drone_tracker_merge_data(idx, &s_uas);
    make_frame(&s_frame, 0xE1, RID_TRANSPORT_WIFI_BEACON, 103 * S);
    TEST_ASSERT_EQUAL(DRONE_UPDATE_TABLE_FULL, drone_tracker_update(&s_frame, NULL));
    TEST_ASSERT_EQUAL_UINT32(1, drone_tracker_get_table_full_count());

    // 61 s later all old records are expired -> the new drone gets a record
    make_frame(&s_frame, 0xE2, RID_TRANSPORT_WIFI_BEACON, 164 * S);
    TEST_ASSERT_EQUAL(DRONE_UPDATE_NEW, drone_tracker_update(&s_frame, NULL));
    TEST_ASSERT_EQUAL_UINT32(1, drone_tracker_get_count());
}

/* ---------- Mutex step: copy of a record for the display ---------- */

static drone_record_t s_copy;       // about 1 KB, keep it off the stack

TEST_CASE("copy: the record is copied with its data", "[drone_tracker]")
{
    uint32_t index = 0;
    drone_tracker_init();
    make_frame(&s_frame, 0x01, RID_TRANSPORT_BLE5, 1000);
    drone_tracker_update(&s_frame, &index);
    make_basic_id(&s_uas, ODID_IDTYPE_SERIAL_NUMBER, "SN-COPY-1");
    TEST_ASSERT_TRUE(drone_tracker_merge_data(index, &s_uas));

    memset(&s_copy, 0, sizeof(s_copy));
    TEST_ASSERT_TRUE(drone_tracker_copy(index, &s_copy));
    TEST_ASSERT_TRUE(s_copy.in_use);
    TEST_ASSERT_TRUE(drone_tracker_has_uas_id(&s_copy));
    TEST_ASSERT_EQUAL_STRING("SN-COPY-1", s_copy.uas.BasicID[0].UASID);
    TEST_ASSERT_EQUAL_INT8(-50, s_copy.last_rssi);

    // The copy does not change when the table changes later
    odid_initUasData(&s_uas);
    s_uas.LocationValid = 1;
    s_uas.Location.Latitude = 49.8;
    TEST_ASSERT_TRUE(drone_tracker_merge_data(index, &s_uas));
    TEST_ASSERT_FALSE(s_copy.uas.LocationValid);
}

TEST_CASE("copy: wrong arguments are rejected", "[drone_tracker]")
{
    uint32_t index = 0;
    drone_tracker_init();
    make_frame(&s_frame, 0x01, RID_TRANSPORT_BLE5, 1000);
    drone_tracker_update(&s_frame, &index);
    TEST_ASSERT_FALSE(drone_tracker_copy(index, NULL));
    TEST_ASSERT_FALSE(drone_tracker_copy(DRONE_TRACKER_MAX_DRONES, &s_copy));
    TEST_ASSERT_FALSE(drone_tracker_copy(index + 1, &s_copy));     // free record
}