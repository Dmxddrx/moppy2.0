
#include "control_manager.h"

#include "main_wheels.h"
#include "motion_controller.h"


/* ============================================================
 * INTERNAL STATE
 * ============================================================ */

#define CONTROL_STATE_DISARMED    0U
#define CONTROL_STATE_ARMED       1U

static volatile uint8_t control_state = CONTROL_STATE_DISARMED;

static volatile uint8_t heartbeat_received = 0U;

static volatile uint32_t last_heartbeat_ms = 0U;


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

volatile uint32_t control_manager_dbg_arm_requests = 0U;
volatile uint32_t control_manager_dbg_arm_denied = 0U;
volatile uint32_t control_manager_dbg_disarm_count = 0U;
volatile uint32_t control_manager_dbg_heartbeat_count = 0U;
volatile uint32_t control_manager_dbg_heartbeat_timeouts = 0U;

volatile uint32_t control_manager_dbg_last_heartbeat_ms = 0U;
volatile uint32_t control_manager_dbg_last_state = 0U;


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

void ControlManager_Init(void)
{
    control_state = CONTROL_STATE_DISARMED;

    heartbeat_received = 0U;
    last_heartbeat_ms = 0U;

    /*
     * Always disable the main drive during initialization.
     * This remains effective even when the Pi is disconnected.
     */
    HAL_GPIO_WritePin(
        MD1_STBY_GPIO_Port,
        MD1_STBY_Pin,
        GPIO_PIN_RESET
    );

    /* Ensure zero motor output. */
    MainWheels_Stop();

    control_manager_dbg_last_state =
        CONTROL_STATE_DISARMED;
}


/* ============================================================
 * HEARTBEAT RECEIVED
 *
 * Called after a valid HEARTBEAT protocol frame.
 * ============================================================ */

void ControlManager_NotifyHeartbeat(void)
{
    last_heartbeat_ms = HAL_GetTick();

    heartbeat_received = 1U;

    control_manager_dbg_last_heartbeat_ms =
        last_heartbeat_ms;

    control_manager_dbg_heartbeat_count++;
}


/* ============================================================
 * ARM REQUEST
 * ============================================================ */

ControlManager_Result_t ControlManager_RequestArm(void)
{
    uint32_t now = HAL_GetTick();

    control_manager_dbg_arm_requests++;

    /*
     * An ARM request is only permitted after a recent
     * Raspberry Pi heartbeat.
     */
    if ((heartbeat_received == 0U) ||
        ((uint32_t)(now - last_heartbeat_ms) >=
         CONTROL_MANAGER_HEARTBEAT_TIMEOUT_MS))
    {
        control_manager_dbg_arm_denied++;

        return CONTROL_MANAGER_RESULT_HEARTBEAT_REQUIRED;
    }

    /* Already armed: keep the current state. */
    if (control_state == CONTROL_STATE_ARMED)
    {
#if CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT
        return CONTROL_MANAGER_RESULT_OK;
#else
        return CONTROL_MANAGER_RESULT_OUTPUT_INHIBITED;
#endif
    }

    /*
     * Every new ARM starts with a zero velocity setpoint.
     * A fresh SET_VELOCITY command is required afterwards.
     */
    MotionController_ClearSetpoint();

    control_state = CONTROL_STATE_ARMED;

#if CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT

    /* Hardware enable is intentionally disabled in Phase 3. */
    HAL_GPIO_WritePin(
        MD1_STBY_GPIO_Port,
        MD1_STBY_Pin,
        GPIO_PIN_SET
    );

    control_manager_dbg_last_state =
        CONTROL_STATE_ARMED;

    return CONTROL_MANAGER_RESULT_OK;

#else

    /*
     * PHASE 3 SAFETY LOCK:
     * Logical ARM is accepted, but the driver remains disabled.
     */
    HAL_GPIO_WritePin(
        MD1_STBY_GPIO_Port,
        MD1_STBY_Pin,
        GPIO_PIN_RESET
    );

    control_manager_dbg_last_state =
        CONTROL_STATE_ARMED;

    return CONTROL_MANAGER_RESULT_OUTPUT_INHIBITED;

#endif
}


/* ============================================================
 * DISARM / STOP
 * ============================================================ */

void ControlManager_Disarm(void)
{
    /*
     * Disable the hardware driver first.
     * This is the immediate safety action.
     */
    HAL_GPIO_WritePin(
        MD1_STBY_GPIO_Port,
        MD1_STBY_Pin,
        GPIO_PIN_RESET
    );

    /* Clear logical state. */
    control_state = CONTROL_STATE_DISARMED;

    /* Immediately request zero PWM output. */
    MainWheels_Stop();

    /* Remove any pending velocity command. */
    MotionController_ClearSetpoint();

    control_manager_dbg_disarm_count++;

    control_manager_dbg_last_state =
        CONTROL_STATE_DISARMED;
}


/* ============================================================
 * HEARTBEAT WATCHDOG
 *
 * Call from the UART communication task.
 * ============================================================ */

void ControlManager_Process(void)
{
    uint32_t now = HAL_GetTick();

    if (control_state != CONTROL_STATE_ARMED)
    {
        return;
    }

    if (heartbeat_received == 0U)
    {
        return;
    }

    if ((uint32_t)(now - last_heartbeat_ms) >=
        CONTROL_MANAGER_HEARTBEAT_TIMEOUT_MS)
    {
        /*
         * Raspberry Pi communication is considered lost.
         * Deassert MD1_STBY and disarm the system.
         */
        control_manager_dbg_heartbeat_timeouts++;

        ControlManager_Disarm();
    }
}


/* ============================================================
 * STATE QUERIES
 * ============================================================ */

bool ControlManager_IsArmed(void)
{
    return (control_state == CONTROL_STATE_ARMED);
}


bool ControlManager_IsDriveOutputEnabled(void)
{
#if CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT

    return (control_state == CONTROL_STATE_ARMED);

#else

    return false;

#endif
}
