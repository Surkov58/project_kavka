#include "rid_parser.h"

// Message pack header: type+version (1 B), single message size (1 B), message count (1 B)
#define RID_PACK_HEADER_LEN 3

rid_parse_status_t rid_parser_parse(const rid_raw_frame_t *frame, ODID_UAS_Data *out)
{
    // Step 1: validate input
    if (frame == NULL || out == NULL ||
        frame->len == 0 || frame->len > RID_RAW_FRAME_MAX_LEN) {
        return RID_PARSE_ERR_INVALID_ARG;
    }

    // Step 2: clear output (the library accumulates results and does not reset Valid flags)
    odid_initUasData(out);

    // Step 3: message type = upper 4 bits of the first byte
    uint8_t msg_type = frame->data[0] >> 4;

    if (msg_type <= ODID_MESSAGETYPE_OPERATOR_ID) {
        // Step 4: single message (0x0-0x5)
        if(frame->len < ODID_MESSAGE_SIZE) {
            return RID_PARSE_ERR_TOO_SHORT;
        }

    } else if (msg_type == ODID_MESSAGETYPE_PACKED) {
        // Step 5: message pack (0xF)
        if(frame->len < RID_PACK_HEADER_LEN) {
            return RID_PARSE_ERR_TOO_SHORT;
        }

        uint8_t msg_size  = frame->data[1];
        uint8_t msg_count = frame->data[2];

        if (msg_size != ODID_MESSAGE_SIZE || msg_count == 0 || msg_count > ODID_PACK_MAX_MESSAGES) {
            return RID_PARSE_ERR_BAD_PACK;
        }

        if (frame->len < RID_PACK_HEADER_LEN + msg_count * ODID_MESSAGE_SIZE) {
            return RID_PARSE_ERR_TOO_SHORT;
        }

    } else {
        // Step 6: reserved types 0x6-0xE
        return RID_PARSE_ERR_UNSUPPORTED;
    }

    // Step 7: decode with the library
    if (decodeOpenDroneID(out, frame->data) == ODID_MESSAGETYPE_INVALID) {
        return RID_PARSE_ERR_DECODE;
    }
    return RID_PARSE_OK;
}

const char *rid_parser_status_str(rid_parse_status_t status)
{
    switch (status) {
    case RID_PARSE_OK:              return "OK";
    case RID_PARSE_ERR_INVALID_ARG: return "INVALID_ARG";
    case RID_PARSE_ERR_TOO_SHORT:   return "TOO_SHORT";
    case RID_PARSE_ERR_UNSUPPORTED: return "UNSUPPORTED";
    case RID_PARSE_ERR_BAD_PACK:    return "BAD_PACK";
    case RID_PARSE_ERR_DECODE:      return "DECODE";
    default:                        return "UNKNOWN";
    }
}