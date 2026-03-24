#include "scan.h"
#include <math.h>
#include <string.h>
#define DEBUG_MODULE "SCAN"
#include "debug.h"

#define MAX_RANGE_MM 3000
#define MIN_RANGE_MM 50

// x, y, z direction unit vectors for each sensor
// front: +x, back: -x, left: +y, right: -y, up: +z
static const float SENSOR_DX[5] = { 1.0f, -1.0f,  0.0f,  0.0f, 0.0f };
static const float SENSOR_DY[5] = { 0.0f,  0.0f,  1.0f, -1.0f, 0.0f };
static const float SENSOR_DZ[5] = { 0.0f,  0.0f,  0.0f,  0.0f, 1.0f };

static const char *SENSOR_NAMES[5] = {
    "FRONT", "BACK", "LEFT", "RIGHT", "UP"
};

void scan_extract_points(uint16_t ranges[5], ScanPacket_t *scan)
{
    static uint32_t call_count = 0;
    call_count++;
    uint8_t do_print = (call_count % 10 == 0);

    // Zero entire struct so unused slots are not A5 garbage
    memset(scan, 0, sizeof(ScanPacket_t));

    // if (do_print) {
    //     DEBUG_PRINT("--- scan ---\n");
    //     DEBUG_PRINT("raw: F=%4dmm B=%4dmm L=%4dmm R=%4dmm U=%4dmm\n",
    //                 ranges[0], ranges[1], ranges[2], ranges[3], ranges[4]);
    // }

    for (int i = 0; i < 5; i++) {
        uint16_t r = ranges[i];
        // if (r < MIN_RANGE_MM || r > MAX_RANGE_MM) {
        //     if (do_print)
        //         DEBUG_PRINT("  [%5s] %5dmm -> INVALID\n", SENSOR_NAMES[i], r);
        //     continue;
        // }

        float dist = (float)r / 1000.0f;
        scan->x[scan->num_points] = dist * SENSOR_DX[i];
        scan->y[scan->num_points] = dist * SENSOR_DY[i];
        scan->z[scan->num_points] = dist * SENSOR_DZ[i];

        // if (do_print)
        //     DEBUG_PRINT("  [%5s] %5dmm -> (%.3f, %.3f, %.3f) m\n",
        //                 SENSOR_NAMES[i], r,
        //                 (double)scan->x[scan->num_points],
        //                 (double)scan->y[scan->num_points],
        //                 (double)scan->z[scan->num_points]);

        scan->num_points++;
    }

    if (do_print)
        DEBUG_PRINT("points: %d valid\n", scan->num_points);
}