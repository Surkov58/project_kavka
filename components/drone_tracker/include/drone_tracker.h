#ifndef DRONE_TRACKER_H
#define DRONE_TRACKER_H

#include <stdint.h>
#include <stdbool.h>
#include "opendroneid.h"
#include "rid_parser.h"

// Size of the drone table (fixed array, no malloc)
#define DRONE_TRACKER_MAX_DRONES      32
#define DRONE_TRACKER_MAC_LEN         6
// Number of values in rid_transport_t (BLE 4, BLE 5, beacon, NAN)
#define DRONE_TRACKER_TRANSPORT_COUNT 4
// BLE 4 sends single messages; each message type 0x0 to 0x5 has its own counter
#define DRONE_TRACKER_BLE4_MSG_TYPES  6
// Default time after the last frame when a drone is removed. The standard does not
// set it; it must cover a full Wi-Fi channel round (9.6 s) and the Wi-Fi/BLE switching.
#define DRONE_TRACKER_DEFAULT_TIMEOUT_US (60LL * 1000 * 1000)   // 60 s

// Counter slots: one for beacon, NAN and BLE 5, one per message type for BLE 4
typedef enum {
    DRONE_SLOT_WIFI_BEACON = 0,
    DRONE_SLOT_WIFI_NAN,
    DRONE_SLOT_BLE5,
    DRONE_SLOT_BLE4_FIRST,        // BLE 4 slot = DRONE_SLOT_BLE4_FIRST + message type
    DRONE_SLOT_COUNT = DRONE_SLOT_BLE4_FIRST + DRONE_TRACKER_BLE4_MSG_TYPES
} drone_slot_t;

// One drone in the table
typedef struct {
    bool          in_use;
    uint8_t       transport_mask;    // bit (1 << rid_transport_t) for each transport seen
    // MAC for each transport (index = rid_transport_t); valid only if its bit is set in transport_mask
    uint8_t       mac[DRONE_TRACKER_TRANSPORT_COUNT][DRONE_TRACKER_MAC_LEN];
    uint16_t      counter_mask;      // bit (1 << slot) when last_counter[slot] is valid
    uint8_t       last_counter[DRONE_SLOT_COUNT];
    int64_t       first_seen_us;
    int64_t       last_seen_us;
    int8_t        last_rssi;
    uint32_t      frame_count;
    ODID_UAS_Data uas;               // merged data; only sections with a Valid flag are copied
} drone_record_t;

// Result of drone_tracker_update()
typedef enum {
    DRONE_UPDATE_NEW = 0,        // a new record was created
    DRONE_UPDATE_EXISTING,       // the frame was added to an existing record
    DRONE_UPDATE_DUPLICATE,      // same counter as last time: same data, do not decode again
    DRONE_UPDATE_TABLE_FULL,     // no free record, the frame was not stored
    DRONE_UPDATE_INVALID_ARG     // NULL frame or unknown transport
} drone_update_status_t;
// The masks must be large enough for all slots and transports
_Static_assert(DRONE_SLOT_COUNT <= 16, "counter_mask is too small");
_Static_assert(DRONE_TRACKER_TRANSPORT_COUNT <= 8, "transport_mask is too small");

// Clear the table
void drone_tracker_init(void);
// Number of records in use
uint32_t drone_tracker_get_count(void);
// Record at table position index (0 to MAX-1); NULL if out of range or not in use
const drone_record_t *drone_tracker_get(uint32_t index);
// Copy the record at table position index into *out (safe from any task).
// Returns false if index is out of range, the record is not in use or out is NULL.
bool drone_tracker_copy(uint32_t index, drone_record_t *out);
// How many new drones were not stored because the table was full
uint32_t drone_tracker_get_table_full_count(void);
// Find the record for the frame's MAC (any transport) or create a new one.
// Always updates last_seen, RSSI and frame count. Returns DRONE_UPDATE_DUPLICATE
// if the counter for this transport (and BLE 4 message type) did not change.
// out_index (may be NULL) gets the table position.
drone_update_status_t drone_tracker_update(const rid_raw_frame_t *frame, uint32_t *out_index);
// Copy the valid parts of uas into the record at index.
// Basic ID is stored by ID type; Auth is not used.
// If uas has a Basic ID, other records with the same UAS ID are merged into this one.
// Returns false if uas is NULL or index is not a used record.
bool drone_tracker_merge_data(uint32_t index, const ODID_UAS_Data *uas);
// Set the time after the last frame when a drone is removed (microseconds).
// drone_tracker_init() sets DRONE_TRACKER_DEFAULT_TIMEOUT_US.
void drone_tracker_set_timeout(int64_t timeout_us);
// Free records not seen for the timeout. Returns the number of freed records.
uint32_t drone_tracker_expire(int64_t now_us);
// True if the record has a UAS ID (a valid Basic ID)
bool drone_tracker_has_uas_id(const drone_record_t *rec);
#endif