
#include "telemetry.h"

#include "uart_link.h"
#include "imu_manager.h"
#include "FreeRTOS.h"
#include "task.h"

#include <stdbool.h>
#include <string.h>


/* ============================================================
 * HARDWARE REFERENCES
 * ============================================================ */

extern UART_HandleTypeDef huart2;

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;


/* ============================================================
 * TELEMETRY CONFIGURATION
 * ============================================================ */

#define TELEMETRY_PERIOD_MS       20U

#define TELEMETRY_PAYLOAD_LEN     33U

#define TELEMETRY_FLAG_MPU_VALID  (1U << 0)
#define TELEMETRY_FLAG_HMC_VALID  (1U << 1)


/* ============================================================
 * TELEMETRY STATE
 * ============================================================ */

static uint8_t initialized = 0U;

static uint16_t sequence_number = 0U;

static uint16_t previous_enc1 = 0U;
static uint16_t previous_enc2 = 0U;

static uint32_t last_telemetry_ms = 0U;


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

volatile uint32_t telemetry_dbg_frames_queued = 0U;
volatile uint32_t telemetry_dbg_queue_rejections = 0U;
volatile uint32_t telemetry_dbg_missing_imu = 0U;
volatile uint32_t telemetry_dbg_last_timestamp = 0U;

volatile uint32_t telemetry_dbg_last_sequence = 0U;
volatile uint32_t telemetry_dbg_payload_errors = 0U;


/* ============================================================
 * SERIALIZATION HELPERS — LITTLE ENDIAN
 * ============================================================ */

static void put_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)(value & 0xFFU);
    dst[1] = (uint8_t)((value >> 8) & 0xFFU);
}


static void put_i16_le(uint8_t *dst, int16_t value)
{
    put_u16_le(dst, (uint16_t)value);
}


static void put_u32_le(uint8_t *dst, uint32_t value)
{
    dst[0] = (uint8_t)(value & 0xFFUL);
    dst[1] = (uint8_t)((value >> 8) & 0xFFUL);
    dst[2] = (uint8_t)((value >> 16) & 0xFFUL);
    dst[3] = (uint8_t)((value >> 24) & 0xFFUL);
}


/* ============================================================
 * ENCODER DELTA — HANDLE 16-BIT WRAP-AROUND
 * ============================================================ */

static int16_t encoder_delta_u16(
    uint16_t current,
    uint16_t previous
)
{
    int32_t delta =
        (int32_t)current - (int32_t)previous;

    if (delta > 32767L)
    {
        delta -= 65536L;
    }
    else if (delta < -32768L)
    {
        delta += 65536L;
    }

    return (int16_t)delta;
}


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

void Telemetry_Init(void)
{
    /*
     * Call after General_Init().
     *
     * General_Init() starts the encoder timer interfaces,
     * so the initial counter values are valid here.
     */

    previous_enc1 =
        (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);

    previous_enc2 =
        (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);

    sequence_number = 0U;

    last_telemetry_ms = HAL_GetTick();

    initialized = 1U;
}


/* ============================================================
 * TELEMETRY TASK STEP
 *
 * Runs from StartTelemetryTask().
 *
 * No UART DMA is started directly here.
 * All frames go through UARTLink_SendFrame().
 * ============================================================ */

void Telemetry_TaskStep(void)
{
    IMU_Data imu_snapshot;

    const IMU_Data *live_imu;

    uint8_t payload[TELEMETRY_PAYLOAD_LEN];

    uint8_t flags = 0U;

    uint32_t now_ms;

    uint16_t enc1_now;
    uint16_t enc2_now;

    int16_t enc1_delta;
    int16_t enc2_delta;

    uint32_t offset = 0U;


    /* Initialize safely if not already initialized. */
    if (initialized == 0U)
    {
        Telemetry_Init();
    }


    /* --------------------------------------------
     * PERIODIC SCHEDULING — 20 ms / 50 Hz
     * -------------------------------------------- */

    now_ms = HAL_GetTick();

    if ((uint32_t)(now_ms - last_telemetry_ms) <
        TELEMETRY_PERIOD_MS)
    {
        return;
    }

    last_telemetry_ms = now_ms;


    /* --------------------------------------------
     * GET IMU DATA
     * -------------------------------------------- */

    live_imu = IMU_GetData();

    if (live_imu == NULL)
    {
        telemetry_dbg_missing_imu++;
        return;
    }

    /*
     * Copy shared IMU data atomically with respect
     * to other FreeRTOS tasks.
     */
    taskENTER_CRITICAL();

    memcpy(
        &imu_snapshot,
        live_imu,
        sizeof(imu_snapshot)
    );

    taskEXIT_CRITICAL();


    /* --------------------------------------------
     * READ ENCODERS
     * -------------------------------------------- */

    enc1_now =
        (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);

    enc2_now =
        (uint16_t)__HAL_TIM_GET_COUNTER(&htim8);


    enc1_delta =
        encoder_delta_u16(
            enc1_now,
            previous_enc1
        );

    enc2_delta =
        encoder_delta_u16(
            enc2_now,
            previous_enc2
        );


    /* --------------------------------------------
     * SENSOR VALIDITY FLAGS
     * -------------------------------------------- */

    if (imu_snapshot.mpu_data_valid)
    {
        flags |= TELEMETRY_FLAG_MPU_VALID;
    }

    if (imu_snapshot.hmc_data_valid)
    {
        flags |= TELEMETRY_FLAG_HMC_VALID;
    }


    /* ====================================================
     * BUILD 33-BYTE TELEMETRY PAYLOAD
     * ==================================================== */

    /*
     * Offset  Size  Field
     * -----------------------------------------------
     * 0       4     HAL timestamp
     * 4       2     Encoder 1 count
     * 6       2     Encoder 2 count
     * 8       2     Encoder 1 delta
     * 10      2     Encoder 2 delta
     * 12      1     Validity flags
     * 13      2     MPU ax
     * 15      2     MPU ay
     * 17      2     MPU az
     * 19      2     MPU temperature raw
     * 21      2     MPU gx
     * 23      2     MPU gy
     * 25      2     MPU gz
     * 27      2     HMC mx
     * 29      2     HMC my
     * 31      2     HMC mz
     *
     * Total = 33 bytes
     */


    /* Timestamp */
    put_u32_le(
        &payload[offset],
        now_ms
    );

    offset += 4U;


    /* Encoder measurements */
    put_u16_le(
        &payload[offset],
        enc1_now
    );

    offset += 2U;


    put_u16_le(
        &payload[offset],
        enc2_now
    );

    offset += 2U;


    put_i16_le(
        &payload[offset],
        enc1_delta
    );

    offset += 2U;


    put_i16_le(
        &payload[offset],
        enc2_delta
    );

    offset += 2U;


    /* Sensor validity */
    payload[offset++] = flags;


    /* MPU6050 accelerometer */
    put_i16_le(&payload[offset], imu_snapshot.mpu_raw.ax);
    offset += 2U;

    put_i16_le(&payload[offset], imu_snapshot.mpu_raw.ay);
    offset += 2U;

    put_i16_le(&payload[offset], imu_snapshot.mpu_raw.az);
    offset += 2U;


    /* MPU6050 temperature */
    put_i16_le(&payload[offset], imu_snapshot.mpu_raw.temp_raw);
    offset += 2U;


    /* MPU6050 gyroscope */
    put_i16_le(&payload[offset], imu_snapshot.mpu_raw.gx);
    offset += 2U;

    put_i16_le(&payload[offset], imu_snapshot.mpu_raw.gy);
    offset += 2U;

    put_i16_le(&payload[offset], imu_snapshot.mpu_raw.gz);
    offset += 2U;


    /* HMC magnetometer */
    put_i16_le(&payload[offset], imu_snapshot.hmc_raw.mx);
    offset += 2U;

    put_i16_le(&payload[offset], imu_snapshot.hmc_raw.my);
    offset += 2U;

    put_i16_le(&payload[offset], imu_snapshot.hmc_raw.mz);
    offset += 2U;


    /* --------------------------------------------
     * PAYLOAD LENGTH VALIDATION
     * -------------------------------------------- */

    if (offset != TELEMETRY_PAYLOAD_LEN)
    {
        telemetry_dbg_payload_errors++;
        return;
    }


    /* --------------------------------------------
     * QUEUE THROUGH THE SHARED UART TX MANAGER
     * -------------------------------------------- */

    if (UARTLink_SendFrame(
            UART_LINK_MSG_TELEMETRY,
            sequence_number,
            payload,
            TELEMETRY_PAYLOAD_LEN
        ))
    {
        /*
         * The queue copies the payload immediately.
         *
         * Update encoder baselines only after the frame
         * has been accepted by the TX queue.
         *
         * If the queue is full, the next frame will
         * include accumulated encoder movement.
         */

        previous_enc1 = enc1_now;
        previous_enc2 = enc2_now;

        telemetry_dbg_frames_queued++;

        telemetry_dbg_last_timestamp = now_ms;
        telemetry_dbg_last_sequence = sequence_number;

        sequence_number++;
    }
    else
    {
        telemetry_dbg_queue_rejections++;
    }
}
