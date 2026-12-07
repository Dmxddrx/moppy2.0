#include "control_manager.h"

#include "motion_controller.h"

#include "FreeRTOS.h"
#include "task.h"


/* ============================================================
 * INTERNAL STATE
 * ============================================================ */

#define CONTROL_STATE_DISARMED       0U
#define CONTROL_STATE_ARM_PENDING    1U
#define CONTROL_STATE_ARMED          2U

static volatile uint8_t control_state = CONTROL_STATE_DISARMED;
static volatile uint8_t heartbeat_received = 0U;
static volatile uint32_t last_heartbeat_ms = 0U;

/* Shared state consumed/produced by the communication task and WheelTask. */
static volatile uint8_t wheel_ready = 0U;
static volatile uint8_t wheel_reset_pending = 1U;


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

volatile uint32_t control_manager_dbg_arm_requests = 0U;
volatile uint32_t control_manager_dbg_arm_denied = 0U;
volatile uint32_t control_manager_dbg_disarm_count = 0U;
volatile uint32_t control_manager_dbg_heartbeat_count = 0U;
volatile uint32_t control_manager_dbg_heartbeat_timeouts = 0U;

volatile uint32_t control_manager_dbg_last_heartbeat_ms = 0U;
volatile uint32_t control_manager_dbg_last_state = CONTROL_STATE_DISARMED;
volatile uint32_t control_manager_dbg_wheel_prepare_count = 0U;
volatile uint32_t control_manager_dbg_chassis_reset_count = 0U;
volatile uint32_t control_manager_dbg_drive_enable_count = 0U;
volatile uint32_t control_manager_dbg_wheel_ready = 0U;


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

void ControlManager_Init(void)
{
    control_state = CONTROL_STATE_DISARMED;
    heartbeat_received = 0U;
    last_heartbeat_ms = 0U;

    wheel_ready = 0U;
    /* Force WheelTask to perform one clean chassis reset after startup. */
    wheel_reset_pending = 1U;

    HAL_GPIO_WritePin(
        MD1_STBY_GPIO_Port,
        MD1_STBY_Pin,
        GPIO_PIN_RESET
    );

    control_manager_dbg_last_state = CONTROL_STATE_DISARMED;
    control_manager_dbg_wheel_ready = 0U;
}


/* ============================================================
 * HEARTBEAT RECEIVED
 * ============================================================ */

void ControlManager_NotifyHeartbeat(void)
{
    uint32_t now = HAL_GetTick();

    taskENTER_CRITICAL();

    last_heartbeat_ms = now;
    heartbeat_received = 1U;
    control_manager_dbg_last_heartbeat_ms = now;
    control_manager_dbg_heartbeat_count++;

    taskEXIT_CRITICAL();
}


/* ============================================================
 * ARM REQUEST
 *
 * The communication task only requests ARM. It never resets chassis
 * internals or enables MD1_STBY. WheelTask completes the preparation.
 * ============================================================ */

ControlManager_Result_t ControlManager_RequestArm(void)
{
    uint32_t now = HAL_GetTick();
    ControlManager_Result_t result;

    taskENTER_CRITICAL();

    control_manager_dbg_arm_requests++;

    if ((heartbeat_received == 0U) ||
        ((uint32_t)(now - last_heartbeat_ms) >=
         CONTROL_MANAGER_HEARTBEAT_TIMEOUT_MS))
    {
        control_manager_dbg_arm_denied++;
        result = CONTROL_MANAGER_RESULT_HEARTBEAT_REQUIRED;
    }
    else if (control_state == CONTROL_STATE_ARMED)
    {
#if CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT
        result = (wheel_ready != 0U)
            ? CONTROL_MANAGER_RESULT_OK
            : CONTROL_MANAGER_RESULT_ARM_PENDING;
#else
        result = CONTROL_MANAGER_RESULT_OUTPUT_INHIBITED;
#endif
    }
    else if (control_state == CONTROL_STATE_ARM_PENDING)
    {
#if CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT
        result = CONTROL_MANAGER_RESULT_ARM_PENDING;
#else
        result = CONTROL_MANAGER_RESULT_OUTPUT_INHIBITED;
#endif
    }
    else
    {
        /*
         * Clear the old request before publishing ARM_PENDING. This call
         * only changes the protected request mailbox; it does not touch
         * chassis state or PWM outputs.
         *
         * Nested taskENTER_CRITICAL is supported by FreeRTOS.
         */
        MotionController_ClearSetpoint();

        HAL_GPIO_WritePin(
            MD1_STBY_GPIO_Port,
            MD1_STBY_Pin,
            GPIO_PIN_RESET
        );

        wheel_ready = 0U;
        wheel_reset_pending = 1U;
        control_state = CONTROL_STATE_ARM_PENDING;
        control_manager_dbg_last_state = CONTROL_STATE_ARM_PENDING;
        control_manager_dbg_wheel_ready = 0U;

#if CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT
        result = CONTROL_MANAGER_RESULT_ARM_PENDING;
#else
        result = CONTROL_MANAGER_RESULT_OUTPUT_INHIBITED;
#endif
    }

    taskEXIT_CRITICAL();

    return result;
}


/* ============================================================
 * DISARM / STOP
 *
 * The standby pin is the immediate hardware disable. Chassis/PWM
 * manipulation is deferred to WheelTask to preserve single ownership.
 * ============================================================ */

void ControlManager_Disarm(void)
{
    taskENTER_CRITICAL();

    /* Immediately disable the main motor driver. */
    HAL_GPIO_WritePin(
        MD1_STBY_GPIO_Port,
        MD1_STBY_Pin,
        GPIO_PIN_RESET
    );

    control_state = CONTROL_STATE_DISARMED;
    wheel_ready = 0U;
    wheel_reset_pending = 1U;

    /* Clear only the shared command mailbox here; WheelTask resets PID. */
    MotionController_ClearSetpoint();

    control_manager_dbg_disarm_count++;
    control_manager_dbg_last_state = CONTROL_STATE_DISARMED;
    control_manager_dbg_wheel_ready = 0U;

    taskEXIT_CRITICAL();
}


/* ============================================================
 * HEARTBEAT WATCHDOG
 *
 * This function is called from the high-priority WheelTask at 50 Hz.
 * ============================================================ */

void ControlManager_Process(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t should_disarm = 0U;

    taskENTER_CRITICAL();

    if ((control_state != CONTROL_STATE_DISARMED) &&
        ((heartbeat_received == 0U) ||
         ((uint32_t)(now - last_heartbeat_ms) >=
          CONTROL_MANAGER_HEARTBEAT_TIMEOUT_MS)))
    {
        should_disarm = 1U;
    }

    taskEXIT_CRITICAL();

    if (should_disarm != 0U)
    {
        control_manager_dbg_heartbeat_timeouts++;
        ControlManager_Disarm();
    }
}


/* ============================================================
 * WHEEL-TASK OWNERSHIP HANDSHAKE
 * ============================================================ */

void ControlManager_WheelTaskStep(void)
{
    uint8_t reset_needed;

    taskENTER_CRITICAL();

    reset_needed = wheel_reset_pending;
    wheel_reset_pending = 0U;

    taskEXIT_CRITICAL();

    if (reset_needed == 0U)
    {
        return;
    }

    /*
     * This is the only path used by ControlManager to reset chassis/PID
     * state. It must execute from WheelTask context.
     */
    MotionController_ResetChassisFromWheelTask();
    control_manager_dbg_chassis_reset_count++;

    taskENTER_CRITICAL();

    if (control_state == CONTROL_STATE_ARM_PENDING)
    {
        uint32_t now = HAL_GetTick();
        uint8_t heartbeat_fresh =
            (heartbeat_received != 0U) &&
            ((uint32_t)(now - last_heartbeat_ms) <
             CONTROL_MANAGER_HEARTBEAT_TIMEOUT_MS);

        if (heartbeat_fresh != 0U)
        {
            /* The chassis reset is complete; now publish readiness. */
            wheel_ready = 1U;
            control_state = CONTROL_STATE_ARMED;

#if CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT
            HAL_GPIO_WritePin(
                MD1_STBY_GPIO_Port,
                MD1_STBY_Pin,
                GPIO_PIN_SET
            );
            control_manager_dbg_drive_enable_count++;
#else
            /* The Phase 6A compile-time drive lock remains authoritative. */
            HAL_GPIO_WritePin(
                MD1_STBY_GPIO_Port,
                MD1_STBY_Pin,
                GPIO_PIN_RESET
            );
#endif

            control_manager_dbg_wheel_prepare_count++;
            control_manager_dbg_last_state = CONTROL_STATE_ARMED;
            control_manager_dbg_wheel_ready = 1U;
        }
        else
        {
            /* Heartbeat expired while arm preparation was pending. */
            HAL_GPIO_WritePin(
                MD1_STBY_GPIO_Port,
                MD1_STBY_Pin,
                GPIO_PIN_RESET
            );

            control_state = CONTROL_STATE_DISARMED;
            wheel_ready = 0U;
            MotionController_ClearSetpoint();

            control_manager_dbg_arm_denied++;
            control_manager_dbg_last_state = CONTROL_STATE_DISARMED;
            control_manager_dbg_wheel_ready = 0U;
        }
    }
    else
    {
        /* Disarmed cleanup is complete; never raise MD1_STBY here. */
        wheel_ready = 0U;
        HAL_GPIO_WritePin(
            MD1_STBY_GPIO_Port,
            MD1_STBY_Pin,
            GPIO_PIN_RESET
        );
        control_manager_dbg_wheel_ready = 0U;
    }

    taskEXIT_CRITICAL();
}


/* ============================================================
 * STATE QUERIES
 * ============================================================ */

bool ControlManager_IsArmed(void)
{
    uint8_t state;

    taskENTER_CRITICAL();
    state = control_state;
    taskEXIT_CRITICAL();

    /* ARM_PENDING accepts a fresh velocity request into the mailbox. */
    return (state == CONTROL_STATE_ARM_PENDING) ||
           (state == CONTROL_STATE_ARMED);
}


bool ControlManager_IsArmPending(void)
{
    uint8_t state;

    taskENTER_CRITICAL();
    state = control_state;
    taskEXIT_CRITICAL();

    return (state == CONTROL_STATE_ARM_PENDING);
}


bool ControlManager_IsDriveOutputEnabled(void)
{
#if CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT
    uint8_t state;
    uint8_t ready;

    taskENTER_CRITICAL();
    state = control_state;
    ready = wheel_ready;
    taskEXIT_CRITICAL();

    return (state == CONTROL_STATE_ARMED) && (ready != 0U);
#else
    return false;
#endif
}
