#pragma once
#include "map.h"
#include <stdint.h>

typedef struct __attribute__((packed)) {
    float   x;
    float   y;
    float   z;
    float   yaw;       // heading to face during travel
    uint8_t valid;
    uint8_t do_spin;   // 1 = do 360 spin on arrival
} WaypointPacket_t;

int frontier_find(OccupancyMap_t *map,
                  float pose_x, float pose_y,
                  WaypointPacket_t *wp,
                  float hover_z);