
#include "motion_controller.h"

#include "chassis_control.h"
#include "control_manager.h"

#include "FreeRTOS.h"
#include "task.h"


/* ============================================================
 * REQUESTED VELOCITY
 *
 * Written by the communication task.
 * Read by WheelTask.
 * ============================================================ */

static int16_t requested_linear_mm_s = 0;
static int16_t requested_angular_cdeg_s = 0;


/*
 * Only WheelTask accesses this flag.
 * It tracks whether this module has applied a chassis command.
 */
static uint8_t chassis_command_active = 0U;


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

volatile uint32_t motion_controller_dbg_commands_accepted = 0U;
volatile uint32_t motion_controller_dbg_range_rejections = 0U;
volatile uint32_t motion_controller_dbg_output_inhibited = 0U;
volatile uint32_t motion_controller_dbg_updates = 0U;

volatile int32_t motion_controller_dbg_linear_mm_s = 0;
volatile int32_t motion_controller_dbg_angular_cdeg_s = 0;


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

void MotionController_Init(void)
{
    requested_linear_mm_s = 0;
    requested_angular_cdeg_s = 0;

    chassis_command_active = 0U;
}


/* ============================================================
 * SET VELOCITY REQUEST
 *
 * Called from CommandProtocol in communication-task context.
 * Does not directly write to the chassis controller.
 * ============================================================ */

bool MotionController_SetVelocity(
    int16_t linear_mm_s,
    int16_t angular_cdeg_s
)
{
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

    taskEXIT_CRITICAL();

    motion_controller_dbg_commands_accepted++;

    motion_controller_dbg_linear_mm_s = linear_mm_s;
    motion_controller_dbg_angular_cdeg_s = angular_cdeg_s;

    return true;
}


/* ============================================================
 * CLEAR REQUESTED VELOCITY
 *
 * Safe to call from the communication task.
 * ============================================================ */

void MotionController_ClearSetpoint(void)
{
    taskENTER_CRITICAL();

    requested_linear_mm_s = 0;
    requested_angular_cdeg_s = 0;

    taskEXIT_CRITICAL();

    motion_controller_dbg_linear_mm_s = 0;
    motion_controller_dbg_angular_cdeg_s = 0;
}


/* ============================================================
 * APPLY VELOCITY — WHEELTASK ONLY
 * ============================================================ */

void MotionController_Update(void)
{
    int16_t linear_mm_s;
    int16_t angular_cdeg_s;


    /*
     * Logical ARM alone is not enough.
     * Both conditions must be true before applying a command.
     */
    if (!ControlManager_IsArmed() ||
        !ControlManager_IsDriveOutputEnabled())
    {
        /*
         * If a previous command was applied, cancel it
         * from WheelTask context.
         */
        if (chassis_command_active != 0U)
        {
            Chassis_CancelMotion();

            chassis_command_active = 0U;
        }

        if (ControlManager_IsArmed() &&
            !ControlManager_IsDriveOutputEnabled())
        {
            motion_controller_dbg_output_inhibited++;
        }

        return;
    }


    /*
     * Take an atomic snapshot of the requested velocity.
     */
    taskENTER_CRITICAL();

    linear_mm_s = requested_linear_mm_s;
    angular_cdeg_s = requested_angular_cdeg_s;

    taskEXIT_CRITICAL();


    /*
     * Convert units:
     *
     * mm/s        -> cm/s
     * centideg/s  -> deg/s
     */
    float linear_cm_s =
        (float)linear_mm_s / 10.0f;

    float angular_deg_s =
        (float)angular_cdeg_s / 100.0f;


    /*
     * Apply velocity through the existing chassis API.
     * WheelTask remains the sole owner of this operation.
     */
    Chassis_SetVelocity(
        linear_cm_s,
        angular_deg_s
    );

    chassis_command_active = 1U;

    motion_controller_dbg_updates++;
}
