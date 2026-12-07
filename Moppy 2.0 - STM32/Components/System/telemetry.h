
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "main.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize telemetry encoder baselines. */
void Telemetry_Init(void);

/* Build and queue one telemetry frame when its period expires. */
void Telemetry_TaskStep(void);


/* ============================================================
 * TELEMETRY DIAGNOSTICS
 * ============================================================ */

extern volatile uint32_t telemetry_dbg_frames_queued;
extern volatile uint32_t telemetry_dbg_queue_rejections;
extern volatile uint32_t telemetry_dbg_missing_imu;
extern volatile uint32_t telemetry_dbg_last_timestamp;

extern volatile uint32_t telemetry_dbg_last_sequence;
extern volatile uint32_t telemetry_dbg_payload_errors;

#ifdef __cplusplus
}
#endif

#endif /* TELEMETRY_H */
