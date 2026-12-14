// Unit tests of the RID search in BLE advertising data (Unity). The radio is not used.
#include <string.h>
#include "unity.h"
#include "ble_rx.h"

// Flags AD structure + RID AD structure (table 14, counter 5, Basic ID)
static size_t make_adv(uint8_t *adv)
{
    size_t pos = 0;
    memset(adv, 0, 40);
    adv[pos++] = 0x02;               // flags AD structure, to test skipping
    adv[pos++] = 0x01;
    adv[pos++] = 0x06;
    adv[pos++] = 0x1E;               // RID AD structure: length 30
    adv[pos++] = 0x16;               // service data, 16-bit UUID
    adv[pos++] = 0xFA;               // UUID 0xFFFA, little endian
    adv[pos++] = 0xFF;
    adv[pos++] = 0x0D;               // app code
    adv[pos++] = 0x05;               // message counter
    adv[pos++] = 0x02;               // Basic ID message
    adv[pos++] = 0x12;
    memcpy(&adv[pos], "TEST-BLE-01", 11);
    pos += 20 + 3;
    return pos;
}

TEST_CASE("RID message is found after another AD structure", "[ble_rx]")
{
    uint8_t adv[40];
    uint8_t counter = 0;
    const uint8_t *msg = NULL;
    size_t msg_len = 0;
    size_t len = make_adv(adv);
    TEST_ASSERT_TRUE(ble_rx_find_rid(adv, len, &counter, &msg, &msg_len));
    TEST_ASSERT_EQUAL_UINT8(5, counter);
    TEST_ASSERT_EQUAL_UINT32(25, msg_len);
    TEST_ASSERT_EQUAL_HEX8(0x02, msg[0]);
}

TEST_CASE("cut RID data (seen from ArduRemoteID) is rejected", "[ble_rx]")
{
    const uint8_t adv[] = {0x1E, 0x16, 0xFA, 0xFF, 0x0D};   // length says 30, only 5 bytes
    uint8_t counter;
    const uint8_t *msg;
    size_t msg_len;
    TEST_ASSERT_FALSE(ble_rx_find_rid(adv, sizeof(adv), &counter, &msg, &msg_len));
}

TEST_CASE("AD structure with length 0 stops the search", "[ble_rx]")
{
    uint8_t adv[40];
    uint8_t counter;
    const uint8_t *msg;
    size_t msg_len;
    size_t len = make_adv(adv);
    adv[0] = 0x00;                   // first AD structure has length 0
    TEST_ASSERT_FALSE(ble_rx_find_rid(adv, len, &counter, &msg, &msg_len));
}

TEST_CASE("other service data is not RID", "[ble_rx]")
{
    uint8_t adv[40];
    uint8_t counter;
    const uint8_t *msg;
    size_t msg_len;
    size_t len = make_adv(adv);
    adv[5] = 0x0F;                   // UUID 0x180F instead of 0xFFFA
    adv[6] = 0x18;
    TEST_ASSERT_FALSE(ble_rx_find_rid(adv, len, &counter, &msg, &msg_len));
}