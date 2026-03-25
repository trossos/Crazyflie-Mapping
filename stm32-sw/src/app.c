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
#define FLIGHT_SPEED_S_PER_M 8.0f    // 0.125 m/s — slow
#define TURN_SPEED_S_PER_M 10.0f 
#define MAX_FLIGHT_DURATION  20.0f   // seconds cap
#define PRE_ROTATE_DURATION  2.5f    // rotate before translating
#define HOVER_Z              0.5f
#define SPIN_STEPS           2       // 2 x 90 = 180 degrees
#define SPIN_STEP_DEG        90.0f
#define SPIN_STEP_DURATION   2.0f    // seconds per 90 degree turn
#define SPIN_SETTLE_MS       500    // ms to wait after each spin step

// per-direction obstacle thresholds
#define OBSTACLE_STOP_FRONT  0.35f
#define OBSTACLE_STOP_BACK   0.20f
#define OBSTACLE_STOP_SIDE   0.20f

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

// ── spin in place ─────────────────────────────────────────────────────────

static void do_spin(float arrival_yaw, float x, float y)
{
    DEBUG_PRINT("Spinning %d steps\n", SPIN_STEPS);

    for (int step = 1; step <= SPIN_STEPS; step++) {
        float target_yaw = arrival_yaw +
                           (SPIN_STEP_DEG * (float)M_PI / 180.0f) * step;

        // relative=true, zero x,y,z — only yaw changes
        // Flow deck holds position naturally, no EKF fighting
        crtpCommanderHighLevelGoTo(
            x, y, HOVER_Z,
            target_yaw,
            SPIN_STEP_DURATION,
            false
        );

        vTaskDelay(M2T((uint32_t)(SPIN_STEP_DURATION * 1000.0f)
                       + SPIN_SETTLE_MS));

        DEBUG_PRINT("Spin step %d/%d done\n", step, SPIN_STEPS);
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
            DEBUG_PRINT("Autonomous disabled\n");
            continue;
        }

        // directional obstacle check — only block if obstacle is
        // in the direction we are actually flying toward
        float dx      = wp.x - current_pose_x;
        float dy      = wp.y - current_pose_y;
        float yaw     = current_pose_yaw;
        float forward = dx * cosf(yaw) + dy * sinf(yaw);
        float lateral = -dx * sinf(yaw) + dy * cosf(yaw);

        int blocked = 0;

        if (forward > 0.1f && current_range_front < OBSTACLE_STOP_FRONT) {
            DEBUG_PRINT("Blocked FRONT %.3fm\n",
                        (double)current_range_front);
            blocked = 1;
        }
        if (forward < -0.1f && current_range_back < OBSTACLE_STOP_BACK) {
            DEBUG_PRINT("Blocked BACK %.3fm\n",
                        (double)current_range_back);
            blocked = 1;
        }
        if (lateral > 0.1f && current_range_left < OBSTACLE_STOP_SIDE) {
            DEBUG_PRINT("Blocked LEFT %.3fm\n",
                        (double)current_range_left);
            blocked = 1;
        }
        if (lateral < -0.1f && current_range_right < OBSTACLE_STOP_SIDE) {
            DEBUG_PRINT("Blocked RIGHT %.3fm\n",
                        (double)current_range_right);
            blocked = 1;
        }

        if (blocked) {
            DEBUG_PRINT("Obstacle in flight direction — skipping\n");
            continue;
        }

        // calculate flight duration
        float dist     = sqrtf(dx*dx + dy*dy);
        float duration = dist * FLIGHT_SPEED_S_PER_M;
        if (duration < 2.0f)               duration = 2.0f;
        if (duration > MAX_FLIGHT_DURATION) duration = MAX_FLIGHT_DURATION;

        DEBUG_PRINT("-> (%.2f,%.2f) yaw=%.1fdeg dist=%.2fm dur=%.1fs\n",
                    (double)wp.x, (double)wp.y,
                    (double)(wp.yaw * 180.0f / (float)M_PI),
                    (double)dist, (double)duration);

        // step 1 — rotate to face frontier before moving
        crtpCommanderHighLevelGoTo(
            current_pose_x, current_pose_y,
            HOVER_Z, wp.yaw,
            PRE_ROTATE_DURATION, false
        );
        vTaskDelay(M2T((uint32_t)(PRE_ROTATE_DURATION * 1000.0f) + 500));

        // step 2 — fly to frontier
        crtpCommanderHighLevelGoTo(
            wp.x, wp.y, HOVER_Z,
            wp.yaw, duration, false
        );
        vTaskDelay(M2T((uint32_t)(duration * 1000.0f)));

        // step 3 — spin on arrival if requested
        if (wp.do_spin) {
            do_spin(wp.yaw, wp.x, wp.y);
        }

        // brief settle before next waypoint
        vTaskDelay(M2T(1000));
    }
}

// ── entry point ───────────────────────────────────────────name────────────

void appMain()
{
    DEBUG_PRINT("Starting mapper + autonomous nav\n");
    xTaskCreate(scanTask,     "scanTask",     300, NULL, 2, NULL);
    xTaskCreate(waypointTask, "waypointTask", 300, NULL, 2, NULL);
    DEBUG_PRINT("Created tasks\n");
}