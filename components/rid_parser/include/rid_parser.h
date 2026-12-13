#ifndef RID_PARSER_H
#define RID_PARSER_H

#include <stdint.h>
#include "opendroneid.h"

// Maximum length of the RID payload carried in one frame
#define RID_RAW_FRAME_MAX_LEN 255

// Transport method according to EN 4709-002
typedef enum {
    RID_TRANSPORT_BLE4_LEGACY,
    RID_TRANSPORT_BLE5,          // extended advertising, PHY is not checked
    RID_TRANSPORT_WIFI_BEACON,
    RID_TRANSPORT_WIFI_NAN
} rid_transport_t;

// One received RID frame as passed by wifi_rx / ble_rx
typedef struct {
    uint8_t         data[RID_RAW_FRAME_MAX_LEN]; // message or message pack starting at the header (no counter)
    uint16_t        len;           // actual data length in bytes
    uint8_t         msg_counter;   // counter from the envelope (EN 4709-002, 5.3.1.2)
    uint8_t         src_mac[6];    // sender MAC address
    int8_t          rssi;          // signal strength in dBm
    uint8_t         wifi_channel;  // Wi-Fi only (1-13), 0 for BLE
    rid_transport_t transport;
    int64_t         timestamp_us;  // esp_timer_get_time()
} rid_raw_frame_t;

// Parse result
typedef enum {
    RID_PARSE_OK = 0,
    RID_PARSE_ERR_INVALID_ARG,   // NULL, length 0 or > RID_RAW_FRAME_MAX_LEN
    RID_PARSE_ERR_TOO_SHORT,     // shorter than 25 B, or 3 + N*25 B for a pack
    RID_PARSE_ERR_UNSUPPORTED,   // message type 0x6-0xE
    RID_PARSE_ERR_BAD_PACK,      // message size != 25 or count outside 1..9
    RID_PARSE_ERR_DECODE         // content rejected by the library
} rid_parse_status_t;

/**
 * Validates the frame and decodes it with the opendroneid library.
 * @param frame  received frame (data starts at the message header)
 * @param out    output; cleared by the function at the start
 * @return       RID_PARSE_OK or the reason for rejection
 */
rid_parse_status_t rid_parser_parse(const rid_raw_frame_t *frame, ODID_UAS_Data *out);

// Status as text for logging
const char *rid_parser_status_str(rid_parse_status_t status);

#endif // RID_PARSER_H