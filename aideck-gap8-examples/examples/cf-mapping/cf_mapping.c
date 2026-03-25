#include "pmsis.h"
#include "bsp/bsp.h"
#include "cpx.h"
#include "map.h"
#include "frontier.h"
#include <string.h>
#include <math.h>

#define MAX_POINTS 5

// ── structs ───────────────────────────────────────────────────────────────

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

// ── CPX IDs ───────────────────────────────────────────────────────────────
#define CPX_F_APP    5
#define CPX_F_MAP   10
#define CPX_F_POSE  11

// ── constants ─────────────────────────────────────────────────────────────
#define MAP_DELTA_END     255
#define FRONTIER_INTERVAL  100    // every 30 scans = 3 seconds
#define HOVER_Z            0.25f  // must match STM32 takeoff height
#define PKT_TYPE_WAYPOINT  0x02  // type tag for outgoing waypoint packets

// ── state ─────────────────────────────────────────────────────────────────
static CPXPacket_t rxPacket;
static CPXPacket_t txPacket;
PI_L2 OccupancyMap_t map;
uint8_t dirty[MAP_SIZE];

// ── send_map_delta ────────────────────────────────────────────────────────

static void send_map_delta(void)
{
    MapChunk_t chunk;
    uint16_t chunk_idx = 0;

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

    // sentinel — tells Python to redraw
    chunk.chunk_index = chunk_idx;
    chunk.row         = MAP_DELTA_END;
    memset(chunk.data, 0, MAP_SIZE);
    cpxInitRoute(CPX_T_GAP8, CPX_T_WIFI_HOST,
                 CPX_F_MAP, &txPacket.route);
    memcpy(txPacket.data, &chunk, sizeof(MapChunk_t));
    txPacket.dataLength = sizeof(MapChunk_t);
    cpxSendPacketBlocking(&txPacket);
}

// ── send_pose ─────────────────────────────────────────────────────────────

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

// ── send_waypoint ─────────────────────────────────────────────────────────

static void send_waypoint(WaypointPacket_t *wp)
{
    // prefix with type tag — STM32 uses this to identify waypoint packets
    // since STM32 cannot filter by CPX function ID
    uint8_t buf[1 + sizeof(WaypointPacket_t)];
    buf[0] = PKT_TYPE_WAYPOINT;
    memcpy(buf + 1, wp, sizeof(WaypointPacket_t));

    cpxInitRoute(CPX_T_GAP8, CPX_T_STM32,
                 CPX_F_APP, &txPacket.route);
    memcpy(txPacket.data, buf, sizeof(buf));
    txPacket.dataLength = sizeof(buf);
    cpxSendPacketBlocking(&txPacket);
}

// ── main loop ─────────────────────────────────────────────────────────────

void start_example(void)
{
    pi_bsp_init();
    cpxInit();
    cpxEnableFunction(CPX_F_APP);

    pi_time_wait_us(500 * 1000);
    cpxPrintToConsole(LOG_TO_CRTP, "CF-Mapper GAP8 ready");
    cpxPrintToConsole(LOG_TO_CRTP, "heap before ibit");
    map_init(&map);
    cpxPrintToConsole(LOG_TO_CRTP, "heap after ibit");
    memset(dirty, 0, sizeof(dirty));

    uint32_t scan_count = 0;
    ScanPacket_t scan;

    while (1) {
        // receive scan from STM32 — unchanged, working
        cpxReceivePacketBlocking(CPX_F_APP, &rxPacket);
        memcpy(&scan, rxPacket.data, sizeof(ScanPacket_t));

        // update map
        map_update(&map,
                   scan.pose_x, scan.pose_y, scan.pose_yaw,
                   scan.x, scan.y, scan.z,
                   scan.num_points);

        // debug log
        // if (scan_count % 10 == 0) {
        //     cpxPrintToConsole(LOG_TO_CRTP,
        //         "scan #%u pts=%u pose=(%.2f,%.2f)",
        //         (unsigned)scan_count,
        //         (unsigned)scan.num_points,
        //         (double)scan.pose_x,
        //         (double)scan.pose_y);
        // }

        // send pose + map delta every scan
        send_pose(scan.pose_x, scan.pose_y, scan.pose_yaw, &scan);
        send_map_delta();

        // frontier detection every FRONTIER_INTERVAL scans
        if (scan_count % FRONTIER_INTERVAL == 0) {
            WaypointPacket_t wp;
            int found = frontier_find(&map,
                                      scan.pose_x, scan.pose_y,
                                      &wp, HOVER_Z);
            if (found) {
                cpxPrintToConsole(LOG_TO_CRTP,
                    "frontier: (%.2f,%.2f)",
                    (double)wp.x, (double)wp.y);
            } else {
                cpxPrintToConsole(LOG_TO_CRTP, "frontier: none");
                wp.valid = 0;
            }
            send_waypoint(&wp);
        }

        scan_count++;
    }
}

int main(void)
{
    return pmsis_kickoff((void *)start_example);
}