#include "drone_tracker.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

// The drone table (static = visible only in this file)
static drone_record_t s_drones[DRONE_TRACKER_MAX_DRONES];
// New drones not stored because the table was full
static uint32_t s_table_full_count = 0;
// Time after the last frame when a drone is removed
static int64_t s_timeout_us = DRONE_TRACKER_DEFAULT_TIMEOUT_US;
// Mutex for the table: rid_task writes, the display task reads
static StaticSemaphore_t s_lock_buffer;     // memory for the mutex (no malloc)
static SemaphoreHandle_t s_lock = NULL;

static void tracker_lock(void)
{
    xSemaphoreTake(s_lock, portMAX_DELAY);  // with portMAX_DELAY it waits until it gets the mutex
}

static void tracker_unlock(void)
{
    xSemaphoreGive(s_lock);
}
void drone_tracker_init(void)
{
        if (s_lock == NULL) {
        s_lock = xSemaphoreCreateMutexStatic(&s_lock_buffer);  // only once (tests call init many times)
    }
    memset(s_drones, 0, sizeof(s_drones));
    s_table_full_count = 0;
    s_timeout_us = DRONE_TRACKER_DEFAULT_TIMEOUT_US;
}

uint32_t drone_tracker_get_count(void)
{
    uint32_t count = 0;
    tracker_lock();
    for (uint32_t i = 0; i < DRONE_TRACKER_MAX_DRONES; i++) {
        if (s_drones[i].in_use) {
            count++;
        }
    }
    tracker_unlock();
    return count;
}

const drone_record_t *drone_tracker_get(uint32_t index)
{
    if (index >= DRONE_TRACKER_MAX_DRONES || !s_drones[index].in_use) {
        return NULL;
    }
    return &s_drones[index];
}

bool drone_tracker_copy(uint32_t index, drone_record_t *out)
{
    if (out == NULL || index >= DRONE_TRACKER_MAX_DRONES) {
        return false;
    }
    tracker_lock();
    if (!s_drones[index].in_use) {
        tracker_unlock();
        return false;
    }
    memcpy(out, &s_drones[index], sizeof(*out));
    tracker_unlock();
    return true;
}
uint32_t drone_tracker_get_table_full_count(void)
{
    tracker_lock();
    uint32_t count = s_table_full_count;
    tracker_unlock();
    return count;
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

// Record without UAS ID that was not seen for the longest time. Returns -1 if none.
static int find_oldest_anonymous(void)
{
    for (int i = 0; i < DRONE_TRACKER_MAX_DRONES; i++) {
        if (!s_drones[i].in_use || drone_tracker_has_uas_id(&s_drones[i])) {
            continue;                 // free or has UAS ID, skip it
        }
        int oldest = i;
        for (int j = i + 1; j < DRONE_TRACKER_MAX_DRONES; j++) {
            if (!s_drones[j].in_use || drone_tracker_has_uas_id(&s_drones[j])) {
                continue;
            }
            if (s_drones[j].last_seen_us < s_drones[oldest].last_seen_us) {
                oldest = j;
            }
        }
        return oldest;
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

// Free expired records. The caller must hold the lock.
static uint32_t expire_unlocked(int64_t now_us)
{
    uint32_t freed = 0;
    for (int i = 0; i < DRONE_TRACKER_MAX_DRONES; i++) {
        if (s_drones[i].in_use && now_us - s_drones[i].last_seen_us >= s_timeout_us) {
            s_drones[i].in_use = false;
            freed++;
        }
    }
    return freed;
}
drone_update_status_t drone_tracker_update(const rid_raw_frame_t *frame, uint32_t *out_index)
{
    if (frame == NULL || frame->transport >= DRONE_TRACKER_TRANSPORT_COUNT) {
        return DRONE_UPDATE_INVALID_ARG;
    }

    drone_update_status_t status = DRONE_UPDATE_EXISTING;
    tracker_lock();
    int idx = find_by_mac(frame->src_mac);
    if (idx < 0) {
        idx = find_free();
        if (idx < 0) {
            expire_unlocked(frame->timestamp_us);  // 1. free expired records
            idx = find_free();
        }
        if (idx < 0) {
            idx = find_oldest_anonymous();             // 2. reuse the oldest record without UAS ID
        }
        if (idx < 0) {
            s_table_full_count++;                      // 3. all records are drones with UAS ID
            tracker_unlock();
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
    tracker_unlock();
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

// True if dst already has a valid Basic ID of this ID type
static bool has_id_type(const ODID_UAS_Data *dst, ODID_idtype_t type)
{
    for(int j = 0; j < ODID_BASIC_ID_MAX_MESSAGES; j++) {
        if (dst->BasicIDValid[j] && dst->BasicID[j].IDType == type) {
            return true;
        }
    }
    return false;
}

// True if the Basic ID can identify a drone: it has a type and is not all zeros
static bool uas_id_usable(const ODID_BasicID_data *id)
{
    if (id->IDType == ODID_IDTYPE_NONE) {
        return false;
    }
    for (int i = 0; i < ODID_ID_SIZE; i++) {
        if (id->UASID[i] != 0) {
            return true;
        }
    }
    return false;
}

// True if a and b share a usable Basic ID: same ID type and same 20 bytes.
// Every valid slot of a is compared with every valid slot of b.
static bool same_uas_id(const ODID_UAS_Data *a, const ODID_UAS_Data *b)
{
    for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
        if (!a->BasicIDValid[i] || !uas_id_usable(&a->BasicID[i])) {
            continue;
        }
        for (int j = 0; j < ODID_BASIC_ID_MAX_MESSAGES; j++) {
            if (!b->BasicIDValid[j] || !uas_id_usable(&b->BasicID[j])) {
                continue;
            }
            if (a->BasicID[i].IDType == b->BasicID[j].IDType &&
                memcmp(a->BasicID[i].UASID, b->BasicID[j].UASID, ODID_ID_SIZE) == 0) {
                return true;
            }
        }
    }
    return false;
}

// Move the data of other into curr. Only what curr does not have yet is taken,
// so newer data in curr is never replaced by older data.
static void merge_record_into(drone_record_t *curr, const drone_record_t *other)
{
    // 1. Transports and MACs: only transports that curr does not have
    for (int t = 0; t < DRONE_TRACKER_TRANSPORT_COUNT; t++) {
        uint8_t bit = (uint8_t)(1 << t);
        if ((other->transport_mask & bit) != 0 && (curr->transport_mask & bit) == 0) {
            memcpy(curr->mac[t], other->mac[t], DRONE_TRACKER_MAC_LEN);
            curr->transport_mask |= bit;
        }
    }

    // 2. Counter slots: only slots that curr does not have
    for(int slot = 0; slot < DRONE_SLOT_COUNT; slot++) {
        uint16_t bit = (uint16_t)(1 << slot);
        if ((other->counter_mask & bit) != 0 && (curr->counter_mask & bit) == 0) {
            curr->last_counter[slot] = other->last_counter[slot];
            curr->counter_mask |= bit;
        }
    }

    // 3. Times, RSSI and frame count
    if (other->first_seen_us < curr->first_seen_us) {
        curr->first_seen_us = other->first_seen_us;    // keep the older first time
    }
        if (other->last_seen_us > curr->last_seen_us) {
        curr->last_seen_us = other->last_seen_us;      // keep the newer last time
        curr->last_rssi    = other->last_rssi;         // RSSI belongs to that time
    }         // keep the newer last time
    curr->frame_count += other->frame_count;

    // 4. Message data: only sections that are not valid in curr
    if (other->uas.LocationValid && !curr->uas.LocationValid) {
        curr->uas.Location = other->uas.Location;
        curr->uas.LocationValid = 1;
    }
    if (other->uas.SelfIDValid && !curr->uas.SelfIDValid) {
        curr->uas.SelfID = other->uas.SelfID;
        curr->uas.SelfIDValid = 1;
    }
    if (other->uas.SystemValid && !curr->uas.SystemValid) {
        curr->uas.System = other->uas.System;
        curr->uas.SystemValid = 1;
    }
    if (other->uas.OperatorIDValid && !curr->uas.OperatorIDValid) {
        curr->uas.OperatorID = other->uas.OperatorID;
        curr->uas.OperatorIDValid = 1;
    }

    // 5. Basic IDs: only ID types that curr does not have
    for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
        if (other->uas.BasicIDValid[i] && !has_id_type(&curr->uas, other->uas.BasicID[i].IDType)) {
            merge_basic_id(&curr->uas, &other->uas.BasicID[i]);
        }
    }
}
bool drone_tracker_merge_data(uint32_t index, const ODID_UAS_Data *uas)
{
    if (uas == NULL || index >= DRONE_TRACKER_MAX_DRONES) {
        return false;                    // bad arguments, the table is not touched
    }
    tracker_lock();
    if (!s_drones[index].in_use) {       // reading the table needs the lock
        tracker_unlock();
        return false;
    }
    ODID_UAS_Data *dst = &s_drones[index].uas;
    bool got_basic_id = false;
    // Basic ID by ID type (the parser puts a single Basic ID message into BasicID[0])
    for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
        if (uas->BasicIDValid[i] && uas->BasicID[i].IDType != ODID_IDTYPE_NONE) {
            merge_basic_id(dst, &uas->BasicID[i]);
            got_basic_id = true;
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
    // Same drone seen as another record (e.g. Wi-Fi and BLE) -> merge it into this one
        if (got_basic_id) {
        for(int i = 0; i < DRONE_TRACKER_MAX_DRONES; i++) {
            if (i == index || !s_drones[i].in_use) {
                continue;
            }
            if (same_uas_id(&s_drones[i].uas, dst)) {
                merge_record_into(&s_drones[index], &s_drones[i]);
                s_drones[i].in_use = false;    // free the other record
            }
        }
    }
    // Auth is not merged (message type 0x2 is reserved in EN 4709-002)
    tracker_unlock();
    return true;
    
}

bool drone_tracker_has_uas_id(const drone_record_t *rec)
{
    if (rec == NULL) {
        return false;
    }
    for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
        if (rec->uas.BasicIDValid[i] && uas_id_usable(&rec->uas.BasicID[i])) {
            return true;
        }
    }
    return false;
}

void drone_tracker_set_timeout(int64_t timeout_us)
{
    if (timeout_us > 0) {
        tracker_lock();
        s_timeout_us = timeout_us;
        tracker_unlock();
    }
}

uint32_t drone_tracker_expire(int64_t now_us)
{
    tracker_lock();
    uint32_t freed = expire_unlocked(now_us);
    tracker_unlock();
    return freed;
}