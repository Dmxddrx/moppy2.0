#include "motion_controller.h"

#include "chassis_control.h"
#include "control_manager.h"

#include "FreeRTOS.h"
#include "task.h"


/* ============================================================
 * REQUESTED VELOCITY MAILBOX
 *
 * Written by the communication task; consumed by WheelTask.
 * ============================================================ */

static int16_t requested_linear_mm_s = 0;
static int16_t requested_angular_cdeg_s = 0;
static uint8_t requested_velocity_valid = 0U;

/* Only WheelTask reads/writes this flag. */
static uint8_t chassis_command_active = 0U;


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

volatile uint32_t motion_controller_dbg_commands_accepted = 0U;
volatile uint32_t motion_controller_dbg_range_rejections = 0U;
volatile uint32_t motion_controller_dbg_output_inhibited = 0U;
volatile uint32_t motion_controller_dbg_updates = 0U;
volatile uint32_t motion_controller_dbg_chassis_resets = 0U;
volatile uint32_t motion_controller_dbg_output_active = 0U;

volatile int32_t motion_controller_dbg_linear_mm_s = 0;
volatile int32_t motion_controller_dbg_angular_cdeg_s = 0;
volatile int32_t motion_controller_dbg_applied_linear_mm_s = 0;
volatile int32_t motion_controller_dbg_applied_angular_cdeg_s = 0;


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

void MotionController_Init(void)
{
    requested_linear_mm_s = 0;
    requested_angular_cdeg_s = 0;
    requested_velocity_valid = 0U;
    chassis_command_active = 0U;

    motion_controller_dbg_linear_mm_s = 0;
    motion_controller_dbg_angular_cdeg_s = 0;
    motion_controller_dbg_applied_linear_mm_s = 0;
    motion_controller_dbg_applied_angular_cdeg_s = 0;
    motion_controller_dbg_output_active = 0U;
}


/* ============================================================
 * SET VELOCITY REQUEST
 *
 * This only updates a protected mailbox. It never calls Chassis_* or
 * writes PWM, including when an ARM request is still being prepared.
 * ============================================================ */

bool MotionController_SetVelocity(
    int16_t linear_mm_s,
    int16_t angular_cdeg_s
)
{
    if (!ControlManager_IsArmed())
    {
        return false;
    }

    if ((linear_mm_s > MOTION_CONTROLLER_MAX_LINEAR_MM_S) ||
        (linear_mm_s < -MOTION_CONTROLLER_MAX_LINEAR_MM_S) ||
        (angular_cdeg_s > MOTION_CONTROLLER_MAX_ANGULAR_CDEG_S) ||
        (angular_cdeg_s < -MOTION_CONTROLLER_MAX_ANGULAR_CDEG_S))
    {
        motion_controller_dbg_range_rejections++;
        return false;
    }

    taskENTER_CRITICAL();

    requested_linear_mm_s = linear_mm_s;
    requested_angular_cdeg_s = angular_cdeg_s;
    requested_velocity_valid = 1U;

    taskEXIT_CRITICAL();

    motion_controller_dbg_commands_accepted++;
    motion_controller_dbg_linear_mm_s = linear_mm_s;
    motion_controller_dbg_angular_cdeg_s = angular_cdeg_s;

    return true;
}


/* ============================================================
 * CLEAR REQUESTED VELOCITY
 *
 * Communication-task safe: only clears the mailbox. The physical
 * chassis/PID reset is deferred to MotionController_ResetChassisFromWheelTask.
 * ============================================================ */

void MotionController_ClearSetpoint(void)
{
    taskENTER_CRITICAL();

    requested_linear_mm_s = 0;
    requested_angular_cdeg_s = 0;
    requested_velocity_valid = 0U;

    taskEXIT_CRITICAL();

    motion_controller_dbg_linear_mm_s = 0;
    motion_controller_dbg_angular_cdeg_s = 0;
}


/* ============================================================
 * CHASSIS RESET — WHEELTASK ONLY
 * ============================================================ */

void MotionController_ResetChassisFromWheelTask(void)
{
    Chassis_CancelMotion();
    chassis_command_active = 0U;

    motion_controller_dbg_applied_linear_mm_s = 0;
    motion_controller_dbg_applied_angular_cdeg_s = 0;
    motion_controller_dbg_output_active = 0U;
    motion_controller_dbg_chassis_resets++;
}


/* ============================================================
 * APPLY VELOCITY — WHEELTASK ONLY
 * ============================================================ */

void MotionController_Update(void)
{
    int16_t linear_mm_s;
    int16_t angular_cdeg_s;
    uint8_t velocity_valid;

    /* No chassis/PWM command may be applied before the manager is ready. */
    if (!ControlManager_IsDriveOutputEnabled())
    {
        if (chassis_command_active != 0U)
        {
            MotionController_ResetChassisFromWheelTask();
        }

        if (ControlManager_IsArmed())
        {
            motion_controller_dbg_output_inhibited++;
        }

        motion_controller_dbg_output_active = 0U;
        return;
    }

    /* Take an atomic snapshot of the command mailbox. */
    taskENTER_CRITICAL();

    linear_mm_s = requested_linear_mm_s;
    angular_cdeg_s = requested_angular_cdeg_s;
    velocity_valid = requested_velocity_valid;

    taskEXIT_CRITICAL();

    /*
     * A newly armed session starts with zero chassis targets. Do not
     * synthesize a movement command: wait for an explicit fresh request.
     */
    if (velocity_valid == 0U)
    {
        motion_controller_dbg_applied_linear_mm_s = 0;
        motion_controller_dbg_applied_angular_cdeg_s = 0;
        motion_controller_dbg_output_active = 0U;
        return;
    }

    /* Convert mm/s -> cm/s and centidegrees/s -> degrees/s. */
    float linear_cm_s = (float)linear_mm_s / 10.0f;
    float angular_deg_s = (float)angular_cdeg_s / 100.0f;

    Chassis_SetVelocity(linear_cm_s, angular_deg_s);

    chassis_command_active = 1U;
    motion_controller_dbg_updates++;
    motion_controller_dbg_applied_linear_mm_s = linear_mm_s;
    motion_controller_dbg_applied_angular_cdeg_s = angular_cdeg_s;
    motion_controller_dbg_output_active = 1U;
}
