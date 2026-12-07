
#include "command_protocol.h"

#include "control_manager.h"
#include "motion_controller.h"

#include <stdbool.h>
#include <stdint.h>


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

volatile uint32_t command_protocol_dbg_ping_received = 0U;
volatile uint32_t command_protocol_dbg_ping_replied = 0U;

volatile uint32_t command_protocol_dbg_heartbeat_received = 0U;
volatile uint32_t command_protocol_dbg_bad_heartbeat = 0U;

volatile uint32_t command_protocol_dbg_commands_received = 0U;
volatile uint32_t command_protocol_dbg_commands_accepted = 0U;
volatile uint32_t command_protocol_dbg_commands_rejected = 0U;

volatile uint32_t command_protocol_dbg_ack_sent = 0U;
volatile uint32_t command_protocol_dbg_nack_sent = 0U;
volatile uint32_t command_protocol_dbg_tx_queue_failures = 0U;

volatile uint32_t command_protocol_dbg_unsupported_messages = 0U;


/* ============================================================
 * READ SIGNED 16-BIT LITTLE-ENDIAN VALUE
 * ============================================================ */

static int16_t read_i16_le(const uint8_t *data)
{
    uint16_t value =
        (uint16_t)data[0] |
        ((uint16_t)data[1] << 8);

    return (int16_t)value;
}


/* ============================================================
 * SEND COMMAND RESPONSE
 *
 * Payload:
 *   Byte 0: Original command opcode
 *   Byte 1: Result code
 *
 * Sequence number matches the original command.
 * ============================================================ */

static bool send_command_response(
    uint8_t message_type,
    uint16_t sequence,
    uint8_t opcode,
    uint8_t result
)
{
    uint8_t payload[2];

    payload[0] = opcode;
    payload[1] = result;

    bool queued = UARTLink_SendFrame(
        message_type,
        sequence,
        payload,
        sizeof(payload)
    );

    if (!queued)
    {
        command_protocol_dbg_tx_queue_failures++;
        return false;
    }

    if (message_type == UART_LINK_MSG_ACK)
    {
        command_protocol_dbg_ack_sent++;
    }
    else if (message_type == UART_LINK_MSG_NACK)
    {
        command_protocol_dbg_nack_sent++;
    }

    return true;
}


/* ============================================================
 * SEND ACK
 * ============================================================ */

static void send_ack(
    uint16_t sequence,
    uint8_t opcode,
    uint8_t status
)
{
    send_command_response(
        UART_LINK_MSG_ACK,
        sequence,
        opcode,
        status
    );
}


/* ============================================================
 * SEND NACK
 * ============================================================ */

static void send_nack(
    uint16_t sequence,
    uint8_t opcode,
    uint8_t error
)
{
    command_protocol_dbg_commands_rejected++;

    send_command_response(
        UART_LINK_MSG_NACK,
        sequence,
        opcode,
        error
    );
}


/* ============================================================
 * PROCESS ARM
 * ============================================================ */

static void process_arm(
    const UARTLink_Frame_t *frame
)
{
    const uint8_t opcode = COMMAND_OPCODE_ARM;

    if (frame->length != 1U)
    {
        send_nack(
            frame->sequence,
            opcode,
            COMMAND_ERROR_BAD_LENGTH
        );

        return;
    }

    ControlManager_Result_t result =
        ControlManager_RequestArm();


    if (result == CONTROL_MANAGER_RESULT_HEARTBEAT_REQUIRED)
    {
        send_nack(
            frame->sequence,
            opcode,
            COMMAND_ERROR_HEARTBEAT_REQUIRED
        );

        return;
    }


    if (result == CONTROL_MANAGER_RESULT_OUTPUT_INHIBITED)
    {
        send_ack(
            frame->sequence,
            opcode,
            COMMAND_STATUS_OUTPUT_INHIBITED
        );
    }
    else if (result == CONTROL_MANAGER_RESULT_ARM_PENDING)
    {
        send_ack(
            frame->sequence,
            opcode,
            COMMAND_STATUS_ARM_PENDING
        );
    }
    else
    {
        send_ack(
            frame->sequence,
            opcode,
            COMMAND_STATUS_OK
        );
    }

    command_protocol_dbg_commands_accepted++;
}


/* ============================================================
 * PROCESS DISARM
 * ============================================================ */

static void process_disarm(
    const UARTLink_Frame_t *frame
)
{
    const uint8_t opcode = COMMAND_OPCODE_DISARM;

    if (frame->length != 1U)
    {
        send_nack(
            frame->sequence,
            opcode,
            COMMAND_ERROR_BAD_LENGTH
        );

        return;
    }

    ControlManager_Disarm();

    send_ack(
        frame->sequence,
        opcode,
        COMMAND_STATUS_OK
    );

    command_protocol_dbg_commands_accepted++;
}


/* ============================================================
 * PROCESS STOP
 *
 * STOP always disarms the system.
 * It is safe and idempotent to send repeatedly.
 * ============================================================ */

static void process_stop(
    const UARTLink_Frame_t *frame
)
{
    const uint8_t opcode = COMMAND_OPCODE_STOP;

    if (frame->length != 1U)
    {
        send_nack(
            frame->sequence,
            opcode,
            COMMAND_ERROR_BAD_LENGTH
        );

        return;
    }

    ControlManager_Disarm();

    send_ack(
        frame->sequence,
        opcode,
        COMMAND_STATUS_OK
    );

    command_protocol_dbg_commands_accepted++;
}


/* ============================================================
 * PROCESS SET VELOCITY
 *
 * Payload:
 *   [0] opcode
 *   [1..2] linear mm/s, signed int16
 *   [3..4] angular centidegrees/s, signed int16
 * ============================================================ */

static void process_set_velocity(
    const UARTLink_Frame_t *frame
)
{
    const uint8_t opcode = COMMAND_OPCODE_SET_VELOCITY;

    int16_t linear_mm_s;
    int16_t angular_cdeg_s;


    /* Validate exact payload length. */
    if (frame->length != 5U)
    {
        send_nack(
            frame->sequence,
            opcode,
            COMMAND_ERROR_BAD_LENGTH
        );

        return;
    }


    /* Do not accept motion commands while disarmed. */
    if (!ControlManager_IsArmed())
    {
        send_nack(
            frame->sequence,
            opcode,
            COMMAND_ERROR_NOT_ARMED
        );

        return;
    }


    linear_mm_s = read_i16_le(&frame->payload[1]);
    angular_cdeg_s = read_i16_le(&frame->payload[3]);


    /*
     * Store the request in MotionController.
     * WheelTask applies it only if physical output is enabled.
     */
    if (!MotionController_SetVelocity(
            linear_mm_s,
            angular_cdeg_s
        ))
    {
        send_nack(
            frame->sequence,
            opcode,
            COMMAND_ERROR_OUT_OF_RANGE
        );

        return;
    }


    if (!ControlManager_IsDriveOutputEnabled())
    {
#if CONTROL_MANAGER_ALLOW_DRIVE_OUTPUT
        send_ack(
            frame->sequence,
            opcode,
            ControlManager_IsArmPending()
                ? COMMAND_STATUS_ARM_PENDING
                : COMMAND_STATUS_OUTPUT_INHIBITED
        );
#else
        send_ack(
            frame->sequence,
            opcode,
            COMMAND_STATUS_OUTPUT_INHIBITED
        );
#endif
    }
    else
    {
        send_ack(
            frame->sequence,
            opcode,
            COMMAND_STATUS_OK
        );
    }

    command_protocol_dbg_commands_accepted++;
}


/* ============================================================
 * PROCESS COMMAND MESSAGE
 * ============================================================ */

static void process_command(
    const UARTLink_Frame_t *frame
)
{
    uint8_t opcode;

    command_protocol_dbg_commands_received++;

    if (frame->length < 1U)
    {
        send_nack(
            frame->sequence,
            0U,
            COMMAND_ERROR_BAD_LENGTH
        );

        return;
    }

    opcode = frame->payload[0];

    switch (opcode)
    {
        case COMMAND_OPCODE_ARM:
            process_arm(frame);
            break;

        case COMMAND_OPCODE_DISARM:
            process_disarm(frame);
            break;

        case COMMAND_OPCODE_STOP:
            process_stop(frame);
            break;

        case COMMAND_OPCODE_SET_VELOCITY:
            process_set_velocity(frame);
            break;

        default:
            send_nack(
                frame->sequence,
                opcode,
                COMMAND_ERROR_UNKNOWN_OPCODE
            );
            break;
    }
}


/* ============================================================
 * PROCESS RECEIVED UART FRAME
 * ============================================================ */

void CommandProtocol_ProcessFrame(
    const UARTLink_Frame_t *frame
)
{
    if (frame == NULL)
    {
        return;
    }

    switch (frame->type)
    {
        /* ----------------------------------------
         * PING
         * ---------------------------------------- */

        case UART_LINK_MSG_PING:
        {
            command_protocol_dbg_ping_received++;

            if (frame->length != 0U)
            {
                return;
            }

            if (UARTLink_SendFrame(
                    UART_LINK_MSG_PONG,
                    frame->sequence,
                    NULL,
                    0U
                ))
            {
                command_protocol_dbg_ping_replied++;
            }
            else
            {
                command_protocol_dbg_tx_queue_failures++;
            }

            break;
        }


        /* ----------------------------------------
         * HEARTBEAT
         * ---------------------------------------- */

        case UART_LINK_MSG_HEARTBEAT:
        {
            if (frame->length != 0U)
            {
                command_protocol_dbg_bad_heartbeat++;
                return;
            }

            ControlManager_NotifyHeartbeat();

            command_protocol_dbg_heartbeat_received++;

            break;
        }


        /* ----------------------------------------
         * COMMAND
         * ---------------------------------------- */

        case UART_LINK_MSG_COMMAND:
        {
            process_command(frame);
            break;
        }


        /* ----------------------------------------
         * UNSUPPORTED MESSAGE
         * ---------------------------------------- */

        default:
        {
            command_protocol_dbg_unsupported_messages++;
            break;
        }
    }
}


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

void CommandProtocol_Init(void)
{
    UARTLink_SetFrameCallback(
        CommandProtocol_ProcessFrame
    );
}
