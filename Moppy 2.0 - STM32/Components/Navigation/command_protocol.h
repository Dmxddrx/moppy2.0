
#ifndef COMMAND_PROTOCOL_H
#define COMMAND_PROTOCOL_H

#include "uart_link.h"

/* Register the protocol frame callback. */
void CommandProtocol_Init(void);

/* Process one validated incoming frame. */
void CommandProtocol_ProcessFrame(
    const UARTLink_Frame_t *frame
);


/* Diagnostics */
extern volatile uint32_t command_protocol_dbg_ping_received;
extern volatile uint32_t command_protocol_dbg_ping_replied;
extern volatile uint32_t command_protocol_dbg_bad_ping;
extern volatile uint32_t command_protocol_dbg_unsupported_messages;
extern volatile uint32_t command_protocol_dbg_tx_queue_failures;

#endif /* COMMAND_PROTOCOL_H */
