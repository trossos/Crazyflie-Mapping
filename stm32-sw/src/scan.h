#pragma once
#include <stdint.h>

#define MAX_POINTS 5

// <*ScanPacket*>
typedef struct __attribute__((packed)) {
    uint8_t num_points;
    float   x[MAX_POINTS];
    float   y[MAX_POINTS];
    float   z[MAX_POINTS];
    float   pose_x;
    float   pose_y;
    float   pose_yaw;
} ScanPacket_t;
// <*ScanPacket*> 
// Verify size at compile time — should be 1 + 20 + 20 + 20 + 12 = 73 bytes
_Static_assert(sizeof(ScanPacket_t) == 73, "ScanPacket_t size mismatch");

void scan_extract_points(uint16_t ranges[5], ScanPacket_t *scan);