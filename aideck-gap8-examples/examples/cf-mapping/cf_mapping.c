#include "pmsis.h"
#include "bsp/bsp.h"
#include "cpx.h"
#include "map.h"
#include <string.h>
#include <math.h>

#define MAX_POINTS 5

typedef struct __attribute__((packed)) {
    uint8_t num_points;
    float   x[MAX_POINTS];
    float   y[MAX_POINTS];
    float   z[MAX_POINTS];
    float   pose_x;
    float   pose_y;
    float   pose_yaw;
} ScanPacket_t;

typedef struct __attribute__((packed)) {
    uint16_t chunk_index;
    uint8_t  row;
    int8_t   data[MAP_SIZE];
} MapChunk_t;

typedef struct __attribute__((packed)) {
    float pose_x;
    float pose_y;
    float pose_yaw;
    float dist_front;
    float dist_back;
    float dist_left;
    float dist_right;
} PosePacket_t;

#define CPX_F_APP   5
#define CPX_F_MAP  10
#define CPX_F_POSE 11

#define MAP_DELTA_END 255   // sentinel row to signal end of delta

static CPXPacket_t rxPacket;
static CPXPacket_t txPacket;
PI_L2 OccupancyMap_t map;
uint8_t dirty[MAP_SIZE];    // tracks which rows changed since last send

static void send_map_delta(void)
{
    MapChunk_t chunk;
    uint16_t chunk_idx = 0;

    // Send only rows that changed
    for (int row = 0; row < MAP_SIZE; row++) {
        if (!dirty[row]) continue;
        dirty[row] = 0;

        chunk.chunk_index = chunk_idx++;
        chunk.row         = (uint8_t)row;
        memcpy(chunk.data, map.cells[row], MAP_SIZE);

        cpxInitRoute(CPX_T_GAP8, CPX_T_WIFI_HOST,
                     CPX_F_MAP, &txPacket.route);
        memcpy(txPacket.data, &chunk, sizeof(MapChunk_t));
        txPacket.dataLength = sizeof(MapChunk_t);
        cpxSendPacketBlocking(&txPacket);
    }

    // Sentinel — tells Python this delta is complete, redraw now
    chunk.chunk_index = chunk_idx;
    chunk.row         = MAP_DELTA_END;
    memset(chunk.data, 0, MAP_SIZE);
    cpxInitRoute(CPX_T_GAP8, CPX_T_WIFI_HOST,
                 CPX_F_MAP, &txPacket.route);
    memcpy(txPacket.data, &chunk, sizeof(MapChunk_t));
    txPacket.dataLength = sizeof(MapChunk_t);
    cpxSendPacketBlocking(&txPacket);
}

static void send_pose(float px, float py, float pyaw, ScanPacket_t *scan)
{
    PosePacket_t p = {0};
    p.pose_x   = px;
    p.pose_y   = py;
    p.pose_yaw = pyaw;

    for (int i = 0; i < scan->num_points; i++) {
        if (scan->z[i] > 0.01f) continue;
        float d = sqrtf(scan->x[i]*scan->x[i] + scan->y[i]*scan->y[i]);
        if      (scan->x[i] >  0.01f) p.dist_front = d;
        else if (scan->x[i] < -0.01f) p.dist_back  = d;
        else if (scan->y[i] >  0.01f) p.dist_left  = d;
        else if (scan->y[i] < -0.01f) p.dist_right = d;
    }

    cpxInitRoute(CPX_T_GAP8, CPX_T_WIFI_HOST,
                 CPX_F_POSE, &txPacket.route);
    memcpy(txPacket.data, &p, sizeof(PosePacket_t));
    txPacket.dataLength = sizeof(PosePacket_t);
    cpxSendPacketBlocking(&txPacket);
}

void start_example(void)
{
    pi_bsp_init();
    cpxInit();
    cpxEnableFunction(CPX_F_APP);

    pi_time_wait_us(1000 * 1000);
    cpxPrintToConsole(LOG_TO_CRTP, "CF-Mapper GAP8 ready");

    map_init(&map);
    memset(dirty, 0, sizeof(dirty));

    uint32_t scan_count = 0;
    ScanPacket_t scan;

    while (1) {
        cpxReceivePacketBlocking(CPX_F_APP, &rxPacket);
        memcpy(&scan, rxPacket.data, sizeof(ScanPacket_t));

        map_update(&map,
                   scan.pose_x, scan.pose_y, scan.pose_yaw,
                   scan.x, scan.y, scan.z,
                   scan.num_points);

        if (scan_count % 10 == 0) {
            cpxPrintToConsole(LOG_TO_CRTP,
                "scan #%u pts=%u pose=(%.2f,%.2f)",
                (unsigned)scan_count,
                (unsigned)scan.num_points,
                (double)scan.pose_x,
                (double)scan.pose_y);
        }

        // Send pose + delta every scan
        send_pose(scan.pose_x, scan.pose_y, scan.pose_yaw, &scan);
        send_map_delta();

        scan_count++;
    }
}

int main(void)
{
    return pmsis_kickoff((void *)start_example);
}