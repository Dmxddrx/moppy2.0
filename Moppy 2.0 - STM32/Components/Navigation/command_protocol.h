
#ifndef COMMAND_PROTOCOL_H
#define COMMAND_PROTOCOL_H

#include "uart_link.h"

#include <stdint.h>


/* ============================================================
 * COMMAND OPCODES
 * ============================================================ */

typedef enum
{
    COMMAND_OPCODE_ARM           = 0x01U,
    COMMAND_OPCODE_DISARM        = 0x02U,
    COMMAND_OPCODE_STOP          = 0x03U,

    COMMAND_OPCODE_SET_VELOCITY  = 0x10U

} CommandProtocol_Opcode_t;


/* ============================================================
 * ACK / NACK RESULT CODES
 * ============================================================ */

typedef enum
{
    COMMAND_STATUS_OK                  = 0x00U,
    COMMAND_STATUS_OUTPUT_INHIBITED    = 0x01U,
    COMMAND_STATUS_ARM_PENDING         = 0x02U,

    COMMAND_ERROR_BAD_LENGTH           = 0x80U,
    COMMAND_ERROR_UNKNOWN_OPCODE       = 0x81U,
    COMMAND_ERROR_NOT_ARMED            = 0x82U,
    COMMAND_ERROR_HEARTBEAT_REQUIRED   = 0x83U,
    COMMAND_ERROR_OUT_OF_RANGE         = 0x84U,
    COMMAND_ERROR_BAD_HEARTBEAT        = 0x85U

} CommandProtocol_Result_t;


/* ============================================================
 * PUBLIC FUNCTIONS
 * ============================================================ */

void CommandProtocol_Init(void);

void CommandProtocol_ProcessFrame(
    const UARTLink_Frame_t *frame
);


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

extern volatile uint32_t command_protocol_dbg_ping_received;
extern volatile uint32_t command_protocol_dbg_ping_replied;

extern volatile uint32_t command_protocol_dbg_heartbeat_received;
extern volatile uint32_t command_protocol_dbg_bad_heartbeat;

extern volatile uint32_t command_protocol_dbg_commands_received;
extern volatile uint32_t command_protocol_dbg_commands_accepted;
extern volatile uint32_t command_protocol_dbg_commands_rejected;

extern volatile uint32_t command_protocol_dbg_ack_sent;
extern volatile uint32_t command_protocol_dbg_nack_sent;
extern volatile uint32_t command_protocol_dbg_tx_queue_failures;

extern volatile uint32_t command_protocol_dbg_unsupported_messages;


#endif /* COMMAND_PROTOCOL_H */
