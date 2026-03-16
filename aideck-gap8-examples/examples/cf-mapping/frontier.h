#include "map.h"
#include <stdint.h>

// Waypoint packet sent from GAP8 to STM32
typedef struct __attribute__((packed)) {
    float x;       // world frame metres
    float y;
    float z;       // hover height
    float yaw;     // heading (keep current)
    uint8_t valid; // 1 = go here, 0 = no frontier found (stop/hover)
} WaypointPacket_t;

// Find nearest frontier to drone pose and fill waypoint
// Returns 1 if frontier found, 0 if map fully explored
int frontier_find(OccupancyMap_t *map, float pose_x, float pose_y, WaypointPacket_t *wp, float hover_z);