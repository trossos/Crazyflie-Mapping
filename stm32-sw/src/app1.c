#include "app.h"
#include "cpx.h"
#include "cpx_internal_router.h"
#include "FreeRTOS.h"
#include "task.h"
#include "log.h"
#include "crtp_commander_high_level.h"
#include <math.h>
#include <string.h>
#include "param.h"

// autonomous flag — 0 = manual, 1 = autonomous
// controlled from fly.py or cfclient
static uint8_t autonomous_enabled = 0;

PARAM_GROUP_START(mapper)
PARAM_ADD(PARAM_UINT8, autonomous, &autonomous_enabled)
PARAM_GROUP_STOP(mapper)
#include "scan.h"

#define DEBUG_MODULE "MAPPER"
#include "debug.h"

// ── constants ─────────────────────────────────────────────────────────────
#define CPX_F_APP            5
#define PKT_TYPE_WAYPOINT    0x02
#define OBSTACLE_STOP_M      0.25f   // stop if any range below 250mm
#define FLIGHT_SPEED_S_PER_M 4.0f   // 4s per metre = 0.25 m/s (slow)
#define HOVER_Z              0.5f

// ── shared state between tasks ────────────────────────────────────────────
static volatile float current_range_front = 9999.0f;
static volatile float current_range_back  = 9999.0f;
static volatile float current_range_left  = 9999.0f;
static volatile float current_range_right = 9999.0f;
static volatile float current_pose_x      = 0.0f;
static volatile float current_pose_y      = 0.0f;

// ── waypoint struct — must match frontier.h on GAP8 ──────────────────────
typedef struct __attribute__((packed)) {
    float   x;
    float   y;
    float   z;
    float   yaw;
    uint8_t valid;
} WaypointPacket_t;

// ── task 1: scan sender ───────────────────────────────────────────────────

static void scanTask(void *param)
{
    (void)param;
    vTaskDelay(M2T(2000));
    DEBUG_PRINT("Scan task ready\n");

    logVarId_t idFront = logGetVarId("range", "front");
    logVarId_t idBack  = logGetVarId("range", "back");
    logVarId_t idLeft  = logGetVarId("range", "left");
    logVarId_t idRight = logGetVarId("range", "right");
    logVarId_t idUp    = logGetVarId("range", "up");
    logVarId_t idX     = logGetVarId("stateEstimate", "x");
    logVarId_t idY     = logGetVarId("stateEstimate", "y");
    logVarId_t idYaw   = logGetVarId("stateEstimate", "yaw");

    CPXPacket_t txPacket;
    cpxInitRoute(CPX_T_STM32, CPX_T_GAP8,
                 CPX_F_APP, &txPacket.route);

    ScanPacket_t scan;
    uint32_t packet_count = 0;
    TickType_t lastWake = xTaskGetTickCount();

    while (1) {
        uint16_t ranges[5] = {
            (uint16_t)logGetUint(idFront),
            (uint16_t)logGetUint(idBack),
            (uint16_t)logGetUint(idLeft),
            (uint16_t)logGetUint(idRight),
            (uint16_t)logGetUint(idUp),
        };

        // update shared obstacle ranges (mm → metres)
        current_range_front = ranges[0] / 1000.0f;
        current_range_back  = ranges[1] / 1000.0f;
        current_range_left  = ranges[2] / 1000.0f;
        current_range_right = ranges[3] / 1000.0f;

        scan_extract_points(ranges, &scan);

        scan.pose_x   = logGetFloat(idX);
        scan.pose_y   = logGetFloat(idY);
        scan.pose_yaw = logGetFloat(idYaw) * (float)M_PI / 180.0f;

        // update shared pose for waypoint task
        current_pose_x = scan.pose_x;
        current_pose_y = scan.pose_y;

        if (packet_count % 10 == 0) {
            DEBUG_PRINT("pose:(%.2f,%.2f,%.1fdeg) pts=%d pkt#%lu\n",
                        (double)scan.pose_x,
                        (double)scan.pose_y,
                        (double)(scan.pose_yaw * 180.0f / (float)M_PI),
                        scan.num_points,
                        packet_count);
        }

        memcpy(txPacket.data, &scan, sizeof(ScanPacket_t));
        txPacket.dataLength = sizeof(ScanPacket_t);
        cpxSendPacketBlocking(&txPacket);

        packet_count++;
        vTaskDelayUntil(&lastWake, M2T(100));
    }
}

// ── task 2: waypoint receiver ─────────────────────────────────────────────

static void waypointTask(void *param)
{
    (void)param;
    vTaskDelay(M2T(3000));
    DEBUG_PRINT("Waypoint task ready\n");

    CPXPacket_t rxPacket;
    WaypointPacket_t wp;

    while (1) {
        // blocks until any CPX_F_APP packet arrives from GAP8
        cpxInternalRouterReceiveOthers(&rxPacket);

        // filter — only handle waypoint packets
        if (rxPacket.dataLength < 1 + sizeof(WaypointPacket_t)) continue;
        if (rxPacket.data[0] != PKT_TYPE_WAYPOINT) continue;

        memcpy(&wp, rxPacket.data + 1, sizeof(WaypointPacket_t));

        if (!wp.valid) {
            DEBUG_PRINT("No frontier — hovering\n");
            continue;
        }

        // obstacle check before moving
        // In waypointTask, before the obstacle check
        if (!autonomous_enabled) {
            DEBUG_PRINT("Autonomous disabled — ignoring waypoint\n");
            continue;
        }
        float min_range = current_range_front;
        if (current_range_back  < min_range) min_range = current_range_back;
        if (current_range_left  < min_range) min_range = current_range_left;
        if (current_range_right < min_range) min_range = current_range_right;

        if (min_range < OBSTACLE_STOP_M) {
            DEBUG_PRINT("Obstacle %.3fm — skipping waypoint\n",
                        (double)min_range);
            continue;
        }

        // calculate flight duration based on distance and speed
        float dx       = wp.x - current_pose_x;
        float dy       = wp.y - current_pose_y;
        float dist     = sqrtf(dx*dx + dy*dy);
        float duration = dist * FLIGHT_SPEED_S_PER_M;
        if (duration < 1.0f) duration = 1.0f;
        if (duration > 8.0f) duration = 8.0f;

        DEBUG_PRINT("Waypoint (%.2f,%.2f) dist=%.2fm dur=%.1fs\n",
                    (double)wp.x, (double)wp.y,
                    (double)dist, (double)duration);

        crtpCommanderHighLevelGoTo(wp.x, wp.y, wp.z,
                                   wp.yaw, duration,
                                   false);  // absolute world coordinates
    }
}

// ── entry point ───────────────────────────────────────────────────────────

void appMain()
{
    DEBUG_PRINT("Starting mapper + autonomous nav\n");
    xTaskCreate(scanTask,     "scanTask",     300, NULL, 2, NULL);
    xTaskCreate(waypointTask, "waypointTask", 300, NULL, 2, NULL);
    DEBUG_PRINT("Created tasls\n");
}