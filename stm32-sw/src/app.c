#include "app.h"
#include "cpx.h"
#include "cpx_internal_router.h"
#include "FreeRTOS.h"
#include "task.h"
#include "log.h"
#include <math.h>
#include <string.h>

#include "scan.h"

#define DEBUG_MODULE "MAPPER"
#include "debug.h"

#define MAPPER_CPX_FUNCTION CPX_F_APP

void appMain() {
    DEBUG_PRINT("Mapper app starting\n");
    vTaskDelay(M2T(2000));
    DEBUG_PRINT("Mapper ready\n");

    logVarId_t idFront = logGetVarId("range", "front");
    logVarId_t idBack  = logGetVarId("range", "back");
    logVarId_t idLeft  = logGetVarId("range", "left");
    logVarId_t idRight = logGetVarId("range", "right");
    logVarId_t idUp    = logGetVarId("range", "up");
    logVarId_t idX     = logGetVarId("stateEstimate", "x");
    logVarId_t idY     = logGetVarId("stateEstimate", "y");
    logVarId_t idYaw   = logGetVarId("stateEstimate", "yaw");

    // if (idFront == LOG_INVALID || idBack  == LOG_INVALID ||
    //     idLeft  == LOG_INVALID || idRight == LOG_INVALID ||
    //     idUp    == LOG_INVALID) {
    //     DEBUG_PRINT("ERROR: multiranger log vars not found\n");
    // }
    // if (idX == LOG_INVALID || idY == LOG_INVALID || idYaw == LOG_INVALID) {
    //     DEBUG_PRINT("ERROR: stateEstimate log vars not found\n");
    // }

    CPXPacket_t txPacket;
    cpxInitRoute(CPX_T_STM32, CPX_T_WIFI_HOST,
                 MAPPER_CPX_FUNCTION, &txPacket.route);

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

        scan_extract_points(ranges, &scan);

        scan.pose_x   = logGetFloat(idX);
        scan.pose_y   = logGetFloat(idY);
        scan.pose_yaw = logGetFloat(idYaw) * (float)M_PI / 180.0f;

        memcpy(txPacket.data, &scan, sizeof(ScanPacket_t));
        txPacket.dataLength = sizeof(ScanPacket_t);

        if (packet_count % 100 == 0) {
            DEBUG_PRINT("pose: x=%.3f y=%.3f yaw=%.1f deg | pts=%d | pkt#%lu\n",
                        (double)scan.pose_x,
                        (double)scan.pose_y,
                        (double)(scan.pose_yaw * 180.0f / (float)M_PI),
                        scan.num_points,
                        packet_count);
        }

        cpxSendPacketBlocking(&txPacket);
        packet_count++;

        vTaskDelayUntil(&lastWake, M2T(100));
    }
}