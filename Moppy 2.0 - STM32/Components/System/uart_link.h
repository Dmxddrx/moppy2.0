
#ifndef UART_LINK_H
#define UART_LINK_H

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* ============================================================
 * MOPPY UART LINK — PROTOCOL VERSION 1
 * ============================================================ */

/* Frame synchronization */
#define UART_LINK_SYNC_0              0xA5U
#define UART_LINK_SYNC_1              0x5AU

#define UART_LINK_PROTOCOL_VERSION    0x01U

/* Packet limits */
#define UART_LINK_MAX_PAYLOAD         64U
#define UART_LINK_HEADER_SIZE         7U
#define UART_LINK_CRC_SIZE            2U
#define UART_LINK_MAX_FRAME_SIZE      73U

/* Message types */
typedef enum
{
    UART_LINK_MSG_PING       = 0x01U,
    UART_LINK_MSG_PONG       = 0x02U,

    UART_LINK_MSG_TELEMETRY  = 0x10U,

    UART_LINK_MSG_COMMAND    = 0x20U,
    UART_LINK_MSG_ACK        = 0x21U,
    UART_LINK_MSG_NACK       = 0x22U,

    UART_LINK_MSG_HEARTBEAT  = 0x30U

} UARTLink_MessageType_t;


/* ============================================================
 * RECEIVED FRAME
 * ============================================================ */

typedef struct
{
    uint8_t type;
    uint8_t length;
    uint16_t sequence;

    uint8_t payload[UART_LINK_MAX_PAYLOAD];

} UARTLink_Frame_t;


/* Frame callback executes in communication-task context. */
typedef void (*UARTLink_FrameCallback_t)(
    const UARTLink_Frame_t *frame
);


/* ============================================================
 * PUBLIC FUNCTIONS
 * ============================================================ */

/* Initialize USART2 circular DMA reception. */
bool UARTLink_Init(void);

/* Process received data and advance queued DMA transmissions. */
void UARTLink_Process(void);

/* Register the application-level frame callback. */
void UARTLink_SetFrameCallback(
    UARTLink_FrameCallback_t callback
);

/* Queue one complete protocol frame for transmission. */
bool UARTLink_SendFrame(
    uint8_t type,
    uint16_t sequence,
    const uint8_t *payload,
    uint8_t payload_length
);


/* ============================================================
 * HAL CALLBACK FORWARDING
 * ============================================================ */

void UARTLink_OnTxCompleteFromISR(
    UART_HandleTypeDef *huart
);

void UARTLink_OnUartErrorFromISR(
    UART_HandleTypeDef *huart
);


/* ============================================================
 * DEBUG DIAGNOSTICS
 * ============================================================ */

extern volatile uint32_t uart_link_dbg_rx_bytes;
extern volatile uint32_t uart_link_dbg_valid_frames;
extern volatile uint32_t uart_link_dbg_crc_errors;
extern volatile uint32_t uart_link_dbg_bad_versions;
extern volatile uint32_t uart_link_dbg_bad_lengths;

extern volatile uint32_t uart_link_dbg_tx_queued;
extern volatile uint32_t uart_link_dbg_tx_completed;
extern volatile uint32_t uart_link_dbg_tx_queue_full;
extern volatile uint32_t uart_link_dbg_tx_start_failures;
extern volatile uint32_t uart_link_dbg_tx_dma_errors;

extern volatile uint32_t uart_link_dbg_uart_errors;
extern volatile uint32_t uart_link_dbg_rx_restart_failures;


#endif /* UART_LINK_H */
