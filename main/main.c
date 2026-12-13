#include <string.h>
#include "esp_log.h"
#include "rid_parser.h"

static const char *TAG = "main";

void app_main(void)
{
    rid_raw_frame_t frame = {0};   // all bytes set to 0
    ODID_UAS_Data uas;

    // Basic ID message (type 0x0) built by hand according to EN 4709-002
    frame.data[0] = 0x02;  // TODO: header = message type + protocol version
    frame.data[1] = 0x12;  // TODO: ID type + UA type
    memcpy(&frame.data[2], "TEST1234567890ABCDEF", 20);  // UAS ID, 20 characters
    // bytes 22-24 are reserved and stay 0

    frame.len = ODID_MESSAGE_SIZE;
    frame.transport = RID_TRANSPORT_BLE4_LEGACY;

    rid_parse_status_t status = rid_parser_parse(&frame, &uas);
    ESP_LOGI(TAG, "Parse status: %s", rid_parser_status_str(status));

    if (status == RID_PARSE_OK && uas.BasicIDValid[0]) {
        ESP_LOGI(TAG, "UA type: %d, ID type: %d, UAS ID: %s",
                 uas.BasicID[0].UAType, uas.BasicID[0].IDType, uas.BasicID[0].UASID);
    }
}