
#ifndef CONTROL_MANAGER_H
#define CONTROL_MANAGER_H

#include "main.h"

#include <stdbool.h>
#include <stdint.h>


/* ============================================================
 * SAFETY CONFIGURATION
 * ============================================================ */

/*
 * PHASE 3 SAFETY LOCK:
 *
 * 0 = Keep MD1_STBY LOW. Motor driver cannot be enabled
 *     by UART commands.
 *
 * 1 = Allow ARM to enable MD1_STBY.
 *
 * Keep this at 0 during Phase 3 and Phase 4 communication tests.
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

    CONTROL_MANAGER_RESULT_HEARTBEAT_REQUIRED = 0x83U

} ControlManager_Result_t;


/* ============================================================
 * PUBLIC FUNCTIONS
 * ============================================================ */

void ControlManager_Init(void);

void ControlManager_NotifyHeartbeat(void);

ControlManager_Result_t ControlManager_RequestArm(void);

void ControlManager_Disarm(void);

/* Check heartbeat timeout. Call periodically from a task. */
void ControlManager_Process(void);

bool ControlManager_IsArmed(void);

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

#endif /* CONTROL_MANAGER_H */
