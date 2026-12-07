#ifndef CONTROL_MANAGER_H
#define CONTROL_MANAGER_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>

/* ============================================================
 * SAFETY CONFIGURATION
 * ============================================================ */

/*
 * PHASE 6A SAFETY LOCK:
 *
 * 0 = Keep MD1_STBY LOW. UART commands cannot enable the drive.
 * 1 = Permit the WheelTask arming handshake to enable MD1_STBY,
 *     but only after the chassis has been reset in WheelTask context.
 *
 * KEEP AT 0U throughout Phase 6A software validation and Phase 6B
 * motor-driver preflight. Do not change it as part of this patch.
 */
#define CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT    0U

#define CONTROL_MANAGER_HEARTBEAT_TIMEOUT_MS  500U


/* ============================================================
 * CONTROL MANAGER RESULTS
 * ============================================================ */

typedef enum
{
    CONTROL_MANAGER_RESULT_OK = 0x00U,
    CONTROL_MANAGER_RESULT_OUTPUT_INHIBITED = 0x01U,
    CONTROL_MANAGER_RESULT_ARM_PENDING = 0x02U,
    CONTROL_MANAGER_RESULT_HEARTBEAT_REQUIRED = 0x83U

} ControlManager_Result_t;


/* ============================================================
 * PUBLIC FUNCTIONS
 * ============================================================ */

void ControlManager_Init(void);

void ControlManager_NotifyHeartbeat(void);

ControlManager_Result_t ControlManager_RequestArm(void);

/*
 * DISARM immediately pulls MD1_STBY LOW and invalidates the requested
 * velocity. Chassis/PWM state is reset later by WheelTask.
 */
void ControlManager_Disarm(void);

/*
 * Call from WheelTask every 20 ms. The heartbeat watchdog is deliberately
 * checked in WheelTask, not the lower-priority TelemetryTask.
 */
void ControlManager_Process(void);

/*
 * Call at the beginning of WheelTask, before any Chassis_* or PWM update.
 * Performs pending chassis cleanup/arm preparation and only then permits
 * the drive-enable output (when the compile-time safety lock allows it).
 */
void ControlManager_WheelTaskStep(void);

bool ControlManager_IsArmed(void);
bool ControlManager_IsArmPending(void);
bool ControlManager_IsDriveOutputEnabled(void);


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

extern volatile uint32_t control_manager_dbg_arm_requests;
extern volatile uint32_t control_manager_dbg_arm_denied;
extern volatile uint32_t control_manager_dbg_disarm_count;
extern volatile uint32_t control_manager_dbg_heartbeat_count;
extern volatile uint32_t control_manager_dbg_heartbeat_timeouts;

extern volatile uint32_t control_manager_dbg_last_heartbeat_ms;
extern volatile uint32_t control_manager_dbg_last_state;
extern volatile uint32_t control_manager_dbg_wheel_prepare_count;
extern volatile uint32_t control_manager_dbg_chassis_reset_count;
extern volatile uint32_t control_manager_dbg_drive_enable_count;
extern volatile uint32_t control_manager_dbg_wheel_ready;

#endif /* CONTROL_MANAGER_H */
