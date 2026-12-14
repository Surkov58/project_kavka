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