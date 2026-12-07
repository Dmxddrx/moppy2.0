
#ifndef MOTION_CONTROLLER_H
#define MOTION_CONTROLLER_H

#include <stdbool.h>
#include <stdint.h>


/* ============================================================
 * INITIAL COMMAND LIMITS
 * ============================================================ */

/* Linear speed: millimetres per second. */
#define MOTION_CONTROLLER_MAX_LINEAR_MM_S       150

/* Angular speed: centidegrees per second. */
#define MOTION_CONTROLLER_MAX_ANGULAR_CDEG_S  3000


/* ============================================================
 * PUBLIC FUNCTIONS
 * ============================================================ */

void MotionController_Init(void);

bool MotionController_SetVelocity(
    int16_t linear_mm_s,
    int16_t angular_cdeg_s
);

void MotionController_ClearSetpoint(void);

/*
 * Call exclusively from WheelTask.
 * This is the only module that applies remote velocity
 * commands to the chassis controller.
 */
void MotionController_Update(void);


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

extern volatile uint32_t motion_controller_dbg_commands_accepted;
extern volatile uint32_t motion_controller_dbg_range_rejections;
extern volatile uint32_t motion_controller_dbg_output_inhibited;
extern volatile uint32_t motion_controller_dbg_updates;

extern volatile int32_t motion_controller_dbg_linear_mm_s;
extern volatile int32_t motion_controller_dbg_angular_cdeg_s;

#endif /* MOTION_CONTROLLER_H */
