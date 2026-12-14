// Unit tests of the RID search in Wi-Fi frames (Unity). The radio is not used.
#include <string.h>
#include "unity.h"
#include "wifi_rx.h"
#include "opendroneid.h"

static uint8_t s_buf[256];
static ODID_UAS_Data s_uas;          // about 1 KB, keep it off the stack

// Beacon with SSID "TEST" and one RID element (counter 7, pack with one Basic ID).
// Returns the frame length.
static size_t make_beacon(uint8_t *f)
{
    size_t pos = 36;                 // elements start after the fixed beacon fields
    memset(f, 0, sizeof(s_buf));
    f[0] = 0x80;                     // beacon

    f[pos++] = 0x00;                 // SSID element
    f[pos++] = 4;
    memcpy(&f[pos], "TEST", 4);
    pos += 4;

    f[pos++] = 0xDD;                 // RID element (vendor specific)
    f[pos++] = 8 + 1 * ODID_MESSAGE_SIZE;
    f[pos++] = 0xFA;                 // CID
    f[pos++] = 0x0B;
    f[pos++] = 0xBC;
    f[pos++] = 0x0D;                 // vendor type
    f[pos++] = 7;                    // message counter
    f[pos++] = 0xF2;                 // pack header
    f[pos++] = ODID_MESSAGE_SIZE;
    f[pos++] = 1;
    f[pos++] = 0x02;                 // Basic ID message
    f[pos++] = 0x12;
    memcpy(&f[pos], "TEST1234567890ABCDEF", 20);
    pos += 20 + 3;
    return pos;
}

// NAN action frame built by the library (counter 9). Returns the length or < 0.
static int make_nan(void)
{
    const char mac[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
    odid_initUasData(&s_uas);
    s_uas.BasicID[0].UAType = ODID_UATYPE_HELICOPTER_OR_MULTIROTOR;
    s_uas.BasicID[0].IDType = ODID_IDTYPE_SERIAL_NUMBER;
    strncpy(s_uas.BasicID[0].UASID, "TEST-NAN-01", ODID_ID_SIZE);
    s_uas.BasicIDValid[0] = 1;
    return odid_wifi_build_message_pack_nan_action_frame(&s_uas, mac, 9, s_buf, sizeof(s_buf));
}

TEST_CASE("beacon: RID element is found", "[wifi_rx]")
{
    uint8_t counter = 0;
    const uint8_t *pack = NULL;
    size_t pack_len = 0;
    size_t len = make_beacon(s_buf);
    TEST_ASSERT_TRUE(wifi_rx_find_beacon_rid(s_buf, len, &counter, &pack, &pack_len));
    TEST_ASSERT_EQUAL_UINT8(7, counter);
    TEST_ASSERT_EQUAL_UINT32(3 + ODID_MESSAGE_SIZE, pack_len);
    TEST_ASSERT_EQUAL_HEX8(0xF2, pack[0]);
}

TEST_CASE("beacon: element longer than the frame is rejected", "[wifi_rx]")
{
    uint8_t counter;
    const uint8_t *pack;
    size_t pack_len;
    size_t len = make_beacon(s_buf);
    TEST_ASSERT_FALSE(wifi_rx_find_beacon_rid(s_buf, len - 5, &counter, &pack, &pack_len));
}

TEST_CASE("beacon without RID element", "[wifi_rx]")
{
    uint8_t counter;
    const uint8_t *pack;
    size_t pack_len;
    memset(s_buf, 0, sizeof(s_buf));
    s_buf[0] = 0x80;
    s_buf[36] = 0x00;                // only an SSID element
    s_buf[37] = 4;
    memcpy(&s_buf[38], "TEST", 4);
    TEST_ASSERT_FALSE(wifi_rx_find_beacon_rid(s_buf, 42, &counter, &pack, &pack_len));
}

TEST_CASE("NAN: RID message pack is found", "[wifi_rx]")
{
    uint8_t counter = 0;
    const uint8_t *pack = NULL;
    size_t pack_len = 0;
    int len = make_nan();
    TEST_ASSERT_GREATER_THAN(0, len);
    TEST_ASSERT_TRUE(wifi_rx_find_nan_rid(s_buf, (size_t)len, &counter, &pack, &pack_len));
    TEST_ASSERT_EQUAL_UINT8(9, counter);
    TEST_ASSERT_EQUAL_HEX8(0xF2, pack[0]);
}

TEST_CASE("NAN: cut frame is rejected", "[wifi_rx]")
{
    uint8_t counter;
    const uint8_t *pack;
    size_t pack_len;
    int len = make_nan();
    TEST_ASSERT_GREATER_THAN(0, len);
    TEST_ASSERT_FALSE(wifi_rx_find_nan_rid(s_buf, (size_t)len - 10, &counter, &pack, &pack_len));
}