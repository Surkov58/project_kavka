// Unit tests of rid_parser (Unity)
#include <string.h>
#include "unity.h"
#include "rid_parser.h"

static rid_raw_frame_t s_frame;     // static: keep it off the task stack
static ODID_UAS_Data s_uas;

// One Basic ID message (serial number, multirotor) at data
static void put_basic_id(uint8_t *data, const char *id)
{
    memset(data, 0, ODID_MESSAGE_SIZE);
    data[0] = (ODID_MESSAGETYPE_BASIC_ID << 4) | 0x02;    // type 0, version 2
    data[1] = (ODID_IDTYPE_SERIAL_NUMBER << 4) | ODID_UATYPE_HELICOPTER_OR_MULTIROTOR;
    memcpy(&data[2], id, strlen(id));
}

// Message pack header + one Basic ID message
static void make_pack(const char *id)
{
    memset(&s_frame, 0, sizeof(s_frame));
    s_frame.data[0] = (ODID_MESSAGETYPE_PACKED << 4) | 0x02;
    s_frame.data[1] = ODID_MESSAGE_SIZE;
    s_frame.data[2] = 1;
    put_basic_id(&s_frame.data[3], id);
    s_frame.len = 3 + ODID_MESSAGE_SIZE;
}

TEST_CASE("single Basic ID message (BLE 4)", "[rid_parser]")
{
    memset(&s_frame, 0, sizeof(s_frame));
    put_basic_id(s_frame.data, "TEST-BLE-01");
    s_frame.len = ODID_MESSAGE_SIZE;
    TEST_ASSERT_EQUAL(RID_PARSE_OK, rid_parser_parse(&s_frame, &s_uas));
    TEST_ASSERT_TRUE(s_uas.BasicIDValid[0]);
    TEST_ASSERT_EQUAL(ODID_IDTYPE_SERIAL_NUMBER, s_uas.BasicID[0].IDType);
    TEST_ASSERT_EQUAL_STRING("TEST-BLE-01", s_uas.BasicID[0].UASID);
}

TEST_CASE("message pack with one Basic ID (Wi-Fi, BLE 5)", "[rid_parser]")
{
    make_pack("TEST-PACK-01");
    TEST_ASSERT_EQUAL(RID_PARSE_OK, rid_parser_parse(&s_frame, &s_uas));
    TEST_ASSERT_TRUE(s_uas.BasicIDValid[0]);
    TEST_ASSERT_EQUAL_STRING("TEST-PACK-01", s_uas.BasicID[0].UASID);
}

TEST_CASE("wrong input is rejected", "[rid_parser]")
{
    memset(&s_frame, 0, sizeof(s_frame));
    put_basic_id(s_frame.data, "X");
    s_frame.len = ODID_MESSAGE_SIZE;
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_INVALID_ARG, rid_parser_parse(NULL, &s_uas));
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_INVALID_ARG, rid_parser_parse(&s_frame, NULL));

    s_frame.len = 0;
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_INVALID_ARG, rid_parser_parse(&s_frame, &s_uas));
    s_frame.len = RID_RAW_FRAME_MAX_LEN + 1;
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_INVALID_ARG, rid_parser_parse(&s_frame, &s_uas));
    s_frame.len = ODID_MESSAGE_SIZE - 1;
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_TOO_SHORT, rid_parser_parse(&s_frame, &s_uas));
}

TEST_CASE("bad message packs are rejected", "[rid_parser]")
{
    make_pack("X");
    s_frame.data[1] = ODID_MESSAGE_SIZE - 1;                 // wrong message size
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_BAD_PACK, rid_parser_parse(&s_frame, &s_uas));

    make_pack("X");
    s_frame.data[2] = 0;                                     // no messages
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_BAD_PACK, rid_parser_parse(&s_frame, &s_uas));
    s_frame.data[2] = ODID_PACK_MAX_MESSAGES + 1;            // too many messages
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_BAD_PACK, rid_parser_parse(&s_frame, &s_uas));
    s_frame.data[2] = 2;                                     // says 2, but has 1
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_TOO_SHORT, rid_parser_parse(&s_frame, &s_uas));

    make_pack("X");
    s_frame.len = 2;                                         // shorter than the header
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_TOO_SHORT, rid_parser_parse(&s_frame, &s_uas));
}

TEST_CASE("reserved message type is unsupported", "[rid_parser]")
{
    memset(&s_frame, 0, sizeof(s_frame));
    s_frame.data[0] = 0x62;                                  // type 0x6 is reserved
    s_frame.len = ODID_MESSAGE_SIZE;
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_UNSUPPORTED, rid_parser_parse(&s_frame, &s_uas));
}

TEST_CASE("pack with a wrong message inside fails to decode", "[rid_parser]")
{
    make_pack("X");
    s_frame.data[3] = 0x62;                                  // reserved type inside the pack
    TEST_ASSERT_EQUAL(RID_PARSE_ERR_DECODE, rid_parser_parse(&s_frame, &s_uas));
}

TEST_CASE("status strings", "[rid_parser]")
{
    TEST_ASSERT_EQUAL_STRING("OK", rid_parser_status_str(RID_PARSE_OK));
    TEST_ASSERT_EQUAL_STRING("TOO_SHORT", rid_parser_status_str(RID_PARSE_ERR_TOO_SHORT));
    TEST_ASSERT_EQUAL_STRING("UNKNOWN", rid_parser_status_str((rid_parse_status_t)99));
}