#include "app.h"
#include "cpx.h"
#include "cpx_internal_router.h"
#include "FreeRTOS.h"
#include "task.h"
#include "log.h"
#include "crtp_commander_high_level.h"
#include "param.h"
#include <math.h>
#include <string.h>

#include "scan.h"

#define DEBUG_MODULE "MAPPER"
#include "debug.h"

// ── constants ─────────────────────────────────────────────────────────────
#define CPX_F_APP            5
#define PKT_TYPE_WAYPOINT    0x02
#define OBSTACLE_STOP_M      0.25f
#define FLIGHT_SPEED_S_PER_M 8.0f    // 0.25 m/s
#define HOVER_Z              0.25f
#define SPIN_STEP_DEG        90.0f   // degrees per spin step
#define SPIN_STEPS           4       // 4 x 90 = full 360
#define SPIN_STEP_DURATION   3.0f    // seconds per 90 degree turn
#define SPIN_SETTLE_MS       2000    // wait after each step for map to update

// ── autonomous param ──────────────────────────────────────────────────────
static uint8_t autonomous_enabled = 0;

PARAM_GROUP_START(mapper)
PARAM_ADD(PARAM_UINT8, autonomous, &autonomous_enabled)
PARAM_GROUP_STOP(mapper)

// ── shared state ──────────────────────────────────────────────────────────
static volatile float current_range_front = 9999.0f;
static volatile float current_range_back  = 9999.0f;
static volatile float current_range_left  = 9999.0f;
static volatile float current_range_right = 9999.0f;
static volatile float current_pose_x      = 0.0f;
static volatile float current_pose_y      = 0.0f;
static volatile float current_pose_yaw    = 0.0f;

// ── waypoint struct — must match frontier.h on GAP8 ──────────────────────
typedef struct __attribute__((packed)) {
    float   x;
    float   y;
    float   z;
    float   yaw;
    uint8_t valid;
    uint8_t do_spin;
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

        current_range_front = ranges[0] / 1000.0f;
        current_range_back  = ranges[1] / 1000.0f;
        current_range_left  = ranges[2] / 1000.0f;
        current_range_right = ranges[3] / 1000.0f;

        scan_extract_points(ranges, &scan);

        scan.pose_x   = logGetFloat(idX);
        scan.pose_y   = logGetFloat(idY);
        scan.pose_yaw = logGetFloat(idYaw) * (float)M_PI / 180.0f;

        current_pose_x   = scan.pose_x;
        current_pose_y   = scan.pose_y;
        current_pose_yaw = scan.pose_yaw;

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

// ── spin 360 in place ─────────────────────────────────────────────────────
// called after arriving at a frontier to scan all directions

static void do_spin(float arrival_yaw)
{
    DEBUG_PRINT("Spinning 360\n");

    for (int step = 1; step <= SPIN_STEPS; step++) {
        float target_yaw = arrival_yaw +
                           (SPIN_STEP_DEG * (float)M_PI / 180.0f) * step;

        // hold current x,y, just change yaw
        crtpCommanderHighLevelGoTo(
            current_pose_x,
            current_pose_y,
            HOVER_Z,
            target_yaw,
            SPIN_STEP_DURATION,
            false   // absolute
        );

        // wait for turn to complete + map to accumulate scans
        vTaskDelay(M2T((uint32_t)(SPIN_STEP_DURATION * 1000.0f)
                       + SPIN_SETTLE_MS));

        DEBUG_PRINT("Spin step %d/4 done yaw=%.1fdeg\n",
                    step,
                    (double)(target_yaw * 180.0f / (float)M_PI));
    }

    DEBUG_PRINT("Spin complete\n");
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
        cpxInternalRouterReceiveOthers(&rxPacket);

        // filter — only waypoint packets
        if (rxPacket.dataLength < 1 + sizeof(WaypointPacket_t)) continue;
        if (rxPacket.data[0] != PKT_TYPE_WAYPOINT) continue;

        memcpy(&wp, rxPacket.data + 1, sizeof(WaypointPacket_t));

        if (!wp.valid) {
            DEBUG_PRINT("No frontier — hovering\n");
            continue;
        }

        if (!autonomous_enabled) {
            DEBUG_PRINT("Autonomous disabled — ignoring waypoint\n");
            continue;
        }

        // obstacle check
        float min_range = current_range_front;
        if (current_range_back  < min_range) min_range = current_range_back;
        if (current_range_left  < min_range) min_range = current_range_left;
        if (current_range_right < min_range) min_range = current_range_right;

        if (min_range < OBSTACLE_STOP_M) {
            DEBUG_PRINT("Obstacle %.3fm — skipping\n", (double)min_range);
            continue;
        }

        // reject tiny moves
        float dx   = wp.x - current_pose_x;
        float dy   = wp.y - current_pose_y;
        float dist = sqrtf(dx*dx + dy*dy);

        if (dist < 0.5f) {
            DEBUG_PRINT("Waypoint too close %.2fm — skipping\n",
                        (double)dist);
            continue;
        }

        // calculate duration
        float duration = dist * FLIGHT_SPEED_S_PER_M;
        if (duration < 1.0f) duration = 1.0f;
        if (duration > 8.0f) duration = 8.0f;

        DEBUG_PRINT("-> (%.2f,%.2f) yaw=%.1fdeg dist=%.2fm dur=%.1fs\n",
                    (double)wp.x, (double)wp.y,
                    (double)(wp.yaw * 180.0f / (float)M_PI),
                    (double)dist, (double)duration);

        // fly to frontier facing the target direction
        crtpCommanderHighLevelGoTo(wp.x, wp.y, wp.z,
                                   wp.yaw, duration, false);

        // wait for travel to complete
        vTaskDelay(M2T((uint32_t)(duration * 1000.0f)));

        // spin 360 on arrival if requested
        if (wp.do_spin) {
            do_spin(wp.yaw);
        }

        // brief hover to let map settle before next frontier computed
        vTaskDelay(M2T(1000));
    }
}

// ── entry point ───────────────────────────────────────────────────────────

void appMain()
{
    DEBUG_PRINT("Starting mapper + autonomous nav\n");
    xTaskCreate(scanTask,     "scanTask",     300, NULL, 2, NULL);
    xTaskCreate(waypointTask, "waypointTask", 300, NULL, 2, NULL);
    DEBUG_PRINT("Created tasks\n");
}
/*
```

---

## What changed

**`frontier.c`** — added `MIN_FRONTIER_DIST_M` filter, added `atan2f` to compute yaw facing the frontier, sets `do_spin=1`.

**`frontier.h`** — added `do_spin` field to `WaypointPacket_t`.

**`app.c`** — added `do_spin` function that rotates 90° at a time with a settle delay between steps, added `current_pose_yaw` to shared state, waypointTask now waits for travel to complete before spinning, spins using absolute yaw from arrival heading.

---

## Timing per frontier visit
```
Travel to frontier:   dist * 4.0s    (e.g. 1m = 4s)
Spin step 1 (90°):    3s turn + 2s settle = 5s
Spin step 2 (180°):   3s turn + 2s settle = 5s
Spin step 3 (270°):   3s turn + 2s settle = 5s
Spin step 4 (360°):   3s turn + 2s settle = 5s
Settle after spin:    1s
Total per frontier:   ~25s for a 1m move
*/
