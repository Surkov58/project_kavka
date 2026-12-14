// Unit tests of drone_tracker (Unity)
#include <string.h>
#include "unity.h"
#include "drone_tracker.h"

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