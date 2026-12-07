
#include "command_protocol.h"


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

volatile uint32_t command_protocol_dbg_ping_received = 0U;
volatile uint32_t command_protocol_dbg_ping_replied = 0U;
volatile uint32_t command_protocol_dbg_bad_ping = 0U;
volatile uint32_t command_protocol_dbg_unsupported_messages = 0U;
volatile uint32_t command_protocol_dbg_tx_queue_failures = 0U;


/* ============================================================
 * PROCESS RECEIVED FRAME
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

            /* PING currently has no payload. */
            if (frame->length != 0U)
            {
                command_protocol_dbg_bad_ping++;
                return;
            }

            /*
             * Respond with the same sequence number.
             * The Pi uses it to match PONG to PING.
             */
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
         * OTHER MESSAGE TYPES
         *
         * Implement in later phases.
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
