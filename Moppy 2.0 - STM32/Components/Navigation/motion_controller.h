#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>


/* ============================================================
 * INITIAL COMMAND LIMITS
 * ============================================================ */

#define MOTION_CONTROLLER_MAX_LINEAR_MM_S       150
#define MOTION_CONTROLLER_MAX_ANGULAR_CDEG_S   3000


/* ============================================================
 * PUBLIC FUNCTIONS
 * ============================================================ */

void MotionController_Init(void);

bool MotionController_SetVelocity(
    int16_t linear_mm_s,
    int16_t angular_cdeg_s
);

/* Shared command mailbox only; safe from the communication task. */
void MotionController_ClearSetpoint(void);

/*
 * WheelTask-only function. Resets chassis trajectory/PID state and
 * zeroes wheel PWM. Never call from the UART communication task.
 */
void MotionController_ResetChassisFromWheelTask(void);

/* Call exclusively from WheelTask. */
void MotionController_Update(void);


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

extern volatile uint32_t motion_controller_dbg_commands_accepted;
extern volatile uint32_t motion_controller_dbg_range_rejections;
extern volatile uint32_t motion_controller_dbg_output_inhibited;
extern volatile uint32_t motion_controller_dbg_updates;
extern volatile uint32_t motion_controller_dbg_chassis_resets;
extern volatile uint32_t motion_controller_dbg_output_active;

extern volatile int32_t motion_controller_dbg_linear_mm_s;
extern volatile int32_t motion_controller_dbg_angular_cdeg_s;
extern volatile int32_t motion_controller_dbg_applied_linear_mm_s;
extern volatile int32_t motion_controller_dbg_applied_angular_cdeg_s;

#endif /* MOTION_CONTROLLER_H */
