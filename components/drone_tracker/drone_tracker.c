#include "drone_tracker.h"
#include <string.h>

// The drone table (static = visible only in this file)
static drone_record_t s_drones[DRONE_TRACKER_MAX_DRONES];
// New drones not stored because the table was full
static uint32_t s_table_full_count = 0;

void drone_tracker_init(void)
{
    memset(s_drones, 0, sizeof(s_drones));
    s_table_full_count = 0;
}

uint32_t drone_tracker_get_count(void)
{
    uint32_t count = 0;
    for (uint32_t i = 0; i < DRONE_TRACKER_MAX_DRONES; i++) {
        if (s_drones[i].in_use) {
            count++;
        }
    }
    return count;
}

const drone_record_t *drone_tracker_get(uint32_t index)
{
    if (index >= DRONE_TRACKER_MAX_DRONES || !s_drones[index].in_use) {
        return NULL;
    }
    return &s_drones[index];
}

uint32_t drone_tracker_get_table_full_count(void)
{
    return s_table_full_count;
}

// Find the record that already has this MAC for some transport. Returns -1 if none.
static int find_by_mac(const uint8_t *mac)
{
        for (int i = 0; i < DRONE_TRACKER_MAX_DRONES; i++) {
        if (!s_drones[i].in_use) {
            continue;                 // free record, skip it
        }
        for (int t = 0; t < DRONE_TRACKER_TRANSPORT_COUNT; t++) {
            if ((s_drones[i].transport_mask & (1 << t)) != 0 &&
                memcmp(s_drones[i].mac[t], mac, DRONE_TRACKER_MAC_LEN) == 0) {
                return i;
            }
        }
    }
    return -1;
}

// Find the first free record. Returns -1 if the table is full.
static int find_free(void)
{
    for (int i = 0; i < DRONE_TRACKER_MAX_DRONES; i++) {
        if (!s_drones[i].in_use) {
            return i;
        }
    }
    return -1;
}

// Counter slot for the frame, or -1 if it has none
static int counter_slot(const rid_raw_frame_t *frame)
{
    switch (frame->transport) {
    case RID_TRANSPORT_WIFI_BEACON: return DRONE_SLOT_WIFI_BEACON;
    case RID_TRANSPORT_WIFI_NAN:    return DRONE_SLOT_WIFI_NAN;
    case RID_TRANSPORT_BLE5:        return DRONE_SLOT_BLE5;
        case RID_TRANSPORT_BLE4_LEGACY: {
        if (frame->len == 0) {
            return -1;                      // no message type, no counter slot
        }
        int type = frame->data[0] >> 4;     // message type = upper 4 bits
        if (type >= DRONE_TRACKER_BLE4_MSG_TYPES) {
            return -1;                      // no slot for this type (e.g. message pack)
        }
        return DRONE_SLOT_BLE4_FIRST + type;
    }
    default:                        return -1;
}
}
drone_update_status_t drone_tracker_update(const rid_raw_frame_t *frame, uint32_t *out_index)
{
    if (frame == NULL || frame->transport >= DRONE_TRACKER_TRANSPORT_COUNT) {
        return DRONE_UPDATE_INVALID_ARG;
    }

    drone_update_status_t status = DRONE_UPDATE_EXISTING;
    int idx = find_by_mac(frame->src_mac);
    if (idx < 0) {
        idx = find_free();
        if (idx < 0) {
            s_table_full_count++;
            return DRONE_UPDATE_TABLE_FULL;

        }
        memset(&s_drones[idx], 0, sizeof(s_drones[idx]));
        odid_initUasData(&s_drones[idx].uas);    // library defaults (e.g. unknown altitude)
        s_drones[idx].in_use = true;
        s_drones[idx].first_seen_us = frame->timestamp_us;
        status = DRONE_UPDATE_NEW;
    }

    drone_record_t *rec = &s_drones[idx];
    memcpy(rec->mac[frame->transport], frame->src_mac, DRONE_TRACKER_MAC_LEN);
    rec->transport_mask |= (1 << frame->transport);
    rec->last_seen_us = frame->timestamp_us;
    rec->last_rssi    = frame->rssi;
    rec->frame_count++;
    
    int slot = counter_slot(frame);
    if (slot >= 0) {
        uint16_t bit = (uint16_t)(1 << slot);
        if ((rec->counter_mask & bit) != 0 && rec->last_counter[slot] == frame->msg_counter) {
            status = DRONE_UPDATE_DUPLICATE;     // same data as last time
        } else {
            rec->last_counter[slot] = frame->msg_counter;
            rec->counter_mask |= bit;            // the counter in this slot is now valid
        }
    }

    if (out_index != NULL) {
        *out_index = (uint32_t)idx;
    }
    return status;
}

// Store one Basic ID in dst: same ID type -> overwrite, else use a free slot
static void merge_basic_id(ODID_UAS_Data *dst, const ODID_BasicID_data *src)
{
    // 1. Same ID type already stored -> overwrite it
    for (int j = 0; j < ODID_BASIC_ID_MAX_MESSAGES; j++) {
        if (dst->BasicIDValid[j] && dst->BasicID[j].IDType == src->IDType) {
            dst->BasicID[j] = *src;
            return;
        }
    }
    // 2. Not found -> first free slot
    for (int j = 0; j < ODID_BASIC_ID_MAX_MESSAGES; j++) {
        if (!dst->BasicIDValid[j]) {
            dst->BasicID[j] = *src;
            dst->BasicIDValid[j] = 1;
            return;
        }
    }
    // 3. Both slots hold other ID types -> ignore (the standard allows two Basic IDs)
}

bool drone_tracker_merge_data(uint32_t index, const ODID_UAS_Data *uas)
{
    if (uas == NULL || index >= DRONE_TRACKER_MAX_DRONES || !s_drones[index].in_use) {
        return false;
    }
    ODID_UAS_Data *dst = &s_drones[index].uas;

    // Basic ID by ID type (the parser puts a single Basic ID message into BasicID[0])
    for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
        if (uas->BasicIDValid[i] && uas->BasicID[i].IDType != ODID_IDTYPE_NONE) {
            merge_basic_id(dst, &uas->BasicID[i]);
        }
    }

    if (uas->LocationValid) {
        dst->Location = uas->Location;      // copy the whole struct
        dst->LocationValid = 1;
    }
    if (uas->SelfIDValid) {
        dst->SelfID = uas->SelfID;
        dst->SelfIDValid = 1;
    }
    if (uas->SystemValid) {
        dst->System = uas->System;
        dst->SystemValid = 1;
    }
    if (uas->OperatorIDValid) {
        dst->OperatorID = uas->OperatorID;
        dst->OperatorIDValid = 1;
    }
    // Auth is not merged (message type 0x2 is reserved in EN 4709-002)
    return true;
}