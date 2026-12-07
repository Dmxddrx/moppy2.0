
#include "uart_link.h"

#include <string.h>

/* USART2 is configured in main.c by CubeMX. */
extern UART_HandleTypeDef huart2;


/* ============================================================
 * CONFIGURATION
 * ============================================================ */

#define UART_LINK_RX_DMA_SIZE       1024U
#define UART_LINK_TX_QUEUE_DEPTH    8U


/* ============================================================
 * TX QUEUE
 *
 * Only the communication task may enqueue frames or advance
 * the queue. The DMA completion callback only sets a flag.
 * ============================================================ */

typedef struct
{
    uint8_t data[UART_LINK_MAX_FRAME_SIZE];
    uint16_t length;

} UARTLink_TxSlot_t;


static UARTLink_TxSlot_t tx_queue[UART_LINK_TX_QUEUE_DEPTH];

static uint8_t tx_head = 0U;
static uint8_t tx_tail = 0U;
static uint8_t tx_count = 0U;

static volatile uint8_t tx_active = 0U;
static volatile uint8_t tx_complete_pending = 0U;
static volatile uint8_t tx_error_pending = 0U;


/* ============================================================
 * RX CIRCULAR DMA
 * ============================================================ */

static uint8_t rx_dma_buffer[UART_LINK_RX_DMA_SIZE];

static uint16_t rx_dma_read_position = 0U;

static volatile uint8_t rx_restart_pending = 0U;


/* ============================================================
 * FRAME PARSER
 * ============================================================ */

static uint8_t parser_buffer[UART_LINK_MAX_FRAME_SIZE];

static uint16_t parser_position = 0U;
static uint16_t parser_expected_length = 0U;

static UARTLink_FrameCallback_t frame_callback = NULL;

static uint8_t initialized = 0U;


/* ============================================================
 * DIAGNOSTICS
 * ============================================================ */

volatile uint32_t uart_link_dbg_rx_bytes = 0U;
volatile uint32_t uart_link_dbg_valid_frames = 0U;
volatile uint32_t uart_link_dbg_crc_errors = 0U;
volatile uint32_t uart_link_dbg_bad_versions = 0U;
volatile uint32_t uart_link_dbg_bad_lengths = 0U;

volatile uint32_t uart_link_dbg_tx_queued = 0U;
volatile uint32_t uart_link_dbg_tx_completed = 0U;
volatile uint32_t uart_link_dbg_tx_queue_full = 0U;
volatile uint32_t uart_link_dbg_tx_start_failures = 0U;
volatile uint32_t uart_link_dbg_tx_dma_errors = 0U;

volatile uint32_t uart_link_dbg_uart_errors = 0U;
volatile uint32_t uart_link_dbg_rx_restart_failures = 0U;


/* ============================================================
 * CRC16 — CRC-16/CCITT-FALSE
 *
 * Polynomial : 0x1021
 * Initial    : 0xFFFF
 * Final XOR  : 0x0000
 * ============================================================ */

static uint16_t UARTLink_CalculateCRC16(
    const uint8_t *data,
    uint32_t length
)
{
    uint16_t crc = 0xFFFFU;

    for (uint32_t i = 0U; i < length; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);

        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}


/* ============================================================
 * FRAME PARSER RESET
 * ============================================================ */

static void UARTLink_ResetParser(void)
{
    parser_position = 0U;
    parser_expected_length = 0U;
}


/* ============================================================
 * RESYNCHRONIZE AFTER AN INVALID HEADER
 * ============================================================ */

static void UARTLink_ResyncParser(uint8_t received_byte)
{
    UARTLink_ResetParser();

    if (received_byte == UART_LINK_SYNC_0)
    {
        parser_buffer[0] = UART_LINK_SYNC_0;
        parser_position = 1U;
    }
}


/* ============================================================
 * FRAME VALIDATION AND DELIVERY
 * ============================================================ */

static void UARTLink_DeliverFrame(void)
{
    UARTLink_Frame_t frame;

    uint8_t payload_length = parser_buffer[4];

    uint16_t received_crc =
        (uint16_t)parser_buffer[7U + payload_length] |
        ((uint16_t)parser_buffer[8U + payload_length] << 8);

    /*
     * CRC covers:
     * Version + Type + Length + Sequence + Payload.
     * Sync bytes and CRC bytes are excluded.
     */
    uint16_t calculated_crc =
        UARTLink_CalculateCRC16(
            &parser_buffer[2],
            5U + payload_length
        );

    if (received_crc != calculated_crc)
    {
        uart_link_dbg_crc_errors++;
        return;
    }

    frame.type = parser_buffer[3];
    frame.length = payload_length;

    frame.sequence =
        (uint16_t)parser_buffer[5] |
        ((uint16_t)parser_buffer[6] << 8);

    if (payload_length > 0U)
    {
        memcpy(
            frame.payload,
            &parser_buffer[7],
            payload_length
        );
    }

    uart_link_dbg_valid_frames++;

    /*
     * This callback runs from UARTLink_Process(),
     * not from an interrupt.
     */
    if (frame_callback != NULL)
    {
        frame_callback(&frame);
    }
}


/* ============================================================
 * BYTE-BY-BYTE FRAME PARSER
 * ============================================================ */

static void UARTLink_ParseByte(uint8_t received_byte)
{
    /* --------------------------------------------
     * STATE 0: WAIT FOR FIRST SYNC BYTE
     * -------------------------------------------- */

    if (parser_position == 0U)
    {
        if (received_byte == UART_LINK_SYNC_0)
        {
            parser_buffer[0] = received_byte;
            parser_position = 1U;
        }

        return;
    }


    /* --------------------------------------------
     * STATE 1: WAIT FOR SECOND SYNC BYTE
     * -------------------------------------------- */

    if (parser_position == 1U)
    {
        if (received_byte == UART_LINK_SYNC_1)
        {
            parser_buffer[1] = received_byte;
            parser_position = 2U;
        }
        else if (received_byte == UART_LINK_SYNC_0)
        {
            /* Retain the latest possible first sync byte. */
            parser_buffer[0] = UART_LINK_SYNC_0;
        }
        else
        {
            UARTLink_ResetParser();
        }

        return;
    }


    /* Prevent parser buffer overflow. */
    if (parser_position >= UART_LINK_MAX_FRAME_SIZE)
    {
        UARTLink_ResyncParser(received_byte);
        return;
    }


    /* Add the next frame byte. */
    parser_buffer[parser_position++] = received_byte;


    /* --------------------------------------------
     * VERSION VALIDATION
     * -------------------------------------------- */

    if (parser_position == 3U)
    {
        if (parser_buffer[2] != UART_LINK_PROTOCOL_VERSION)
        {
            uart_link_dbg_bad_versions++;
            UARTLink_ResyncParser(received_byte);
            return;
        }
    }


    /* --------------------------------------------
     * PAYLOAD LENGTH VALIDATION
     * -------------------------------------------- */

    if (parser_position == 5U)
    {
        uint8_t payload_length = parser_buffer[4];

        if (payload_length > UART_LINK_MAX_PAYLOAD)
        {
            uart_link_dbg_bad_lengths++;
            UARTLink_ResyncParser(received_byte);
            return;
        }

        /*
         * Total frame:
         * 7-byte header + payload + 2-byte CRC.
         */
        parser_expected_length =
            UART_LINK_HEADER_SIZE +
            payload_length +
            UART_LINK_CRC_SIZE;
    }


    /* --------------------------------------------
     * COMPLETE FRAME
     * -------------------------------------------- */

    if ((parser_expected_length != 0U) &&
        (parser_position == parser_expected_length))
    {
        UARTLink_DeliverFrame();

        UARTLink_ResetParser();
    }
}


/* ============================================================
 * INITIALIZATION
 * ============================================================ */

bool UARTLink_Init(void)
{
    tx_head = 0U;
    tx_tail = 0U;
    tx_count = 0U;

    tx_active = 0U;
    tx_complete_pending = 0U;
    tx_error_pending = 0U;

    rx_dma_read_position = 0U;
    rx_restart_pending = 0U;

    UARTLink_ResetParser();

    if (HAL_UART_Receive_DMA(
            &huart2,
            rx_dma_buffer,
            UART_LINK_RX_DMA_SIZE
        ) != HAL_OK)
    {
        return false;
    }

    initialized = 1U;

    return true;
}


/* ============================================================
 * REGISTER FRAME CALLBACK
 * ============================================================ */

void UARTLink_SetFrameCallback(
    UARTLink_FrameCallback_t callback
)
{
    frame_callback = callback;
}


/* ============================================================
 * QUEUE A FRAME FOR TRANSMISSION
 *
 * Call from the communication task only.
 * Do not call from interrupt context.
 * ============================================================ */

bool UARTLink_SendFrame(
    uint8_t type,
    uint16_t sequence,
    const uint8_t *payload,
    uint8_t payload_length
)
{
    if (initialized == 0U)
    {
        return false;
    }

    if (payload_length > UART_LINK_MAX_PAYLOAD)
    {
        return false;
    }

    if ((payload_length > 0U) && (payload == NULL))
    {
        return false;
    }

    if (tx_count >= UART_LINK_TX_QUEUE_DEPTH)
    {
        uart_link_dbg_tx_queue_full++;
        return false;
    }

    UARTLink_TxSlot_t *slot = &tx_queue[tx_tail];

    uint8_t *frame = slot->data;


    /* Frame synchronization */
    frame[0] = UART_LINK_SYNC_0;
    frame[1] = UART_LINK_SYNC_1;

    /* Header */
    frame[2] = UART_LINK_PROTOCOL_VERSION;
    frame[3] = type;
    frame[4] = payload_length;

    /* Sequence number — little endian */
    frame[5] = (uint8_t)(sequence & 0xFFU);
    frame[6] = (uint8_t)((sequence >> 8) & 0xFFU);

    /* Payload */
    if (payload_length > 0U)
    {
        memcpy(
            &frame[7],
            payload,
            payload_length
        );
    }

    /* CRC */
    uint16_t crc = UARTLink_CalculateCRC16(
        &frame[2],
        5U + payload_length
    );

    uint16_t crc_position = 7U + payload_length;

    frame[crc_position] = (uint8_t)(crc & 0xFFU);
    frame[crc_position + 1U] = (uint8_t)(crc >> 8);

    slot->length =
        UART_LINK_HEADER_SIZE +
        payload_length +
        UART_LINK_CRC_SIZE;

    /* Advance queue tail. */
    tx_tail++;

    if (tx_tail >= UART_LINK_TX_QUEUE_DEPTH)
    {
        tx_tail = 0U;
    }

    tx_count++;

    uart_link_dbg_tx_queued++;

    return true;
}


/* ============================================================
 * TRANSMISSION QUEUE PROCESSING
 * ============================================================ */

static void UARTLink_ProcessTx(void)
{
    /* --------------------------------------------
     * HANDLE DMA TRANSMISSION COMPLETION
     * -------------------------------------------- */

    if (tx_complete_pending != 0U)
    {
        tx_complete_pending = 0U;

        if (tx_active != 0U)
        {
            tx_head++;

            if (tx_head >= UART_LINK_TX_QUEUE_DEPTH)
            {
                tx_head = 0U;
            }

            if (tx_count > 0U)
            {
                tx_count--;
            }

            tx_active = 0U;

            uart_link_dbg_tx_completed++;
        }
    }

    /* --------------------------------------------
     * HANDLE DMA TRANSMISSION ERROR
     * -------------------------------------------- */

    else if (tx_error_pending != 0U)
    {
        tx_error_pending = 0U;

        if (tx_active != 0U)
        {
            /* Discard the failed frame. */
            tx_head++;

            if (tx_head >= UART_LINK_TX_QUEUE_DEPTH)
            {
                tx_head = 0U;
            }

            if (tx_count > 0U)
            {
                tx_count--;
            }

            tx_active = 0U;

            uart_link_dbg_tx_dma_errors++;
        }
    }


    /* --------------------------------------------
     * START NEXT DMA TRANSMISSION
     * -------------------------------------------- */

    if ((tx_active == 0U) && (tx_count > 0U))
    {
        UARTLink_TxSlot_t *slot = &tx_queue[tx_head];

        /*
         * Mark active before starting DMA.
         * The completion callback may arrive very quickly.
         */
        tx_active = 1U;

        HAL_StatusTypeDef status =
            HAL_UART_Transmit_DMA(
                &huart2,
                slot->data,
                slot->length
            );

        if (status == HAL_OK)
        {
            /* DMA now owns this queue slot until completion. */
        }
        else
        {
            tx_active = 0U;

            /*
             * Keep the frame queued.
             * Retry on a later UARTLink_Process() call.
             */
            uart_link_dbg_tx_start_failures++;
        }
    }
}


/* ============================================================
 * RX DMA PROCESSING
 * ============================================================ */

static void UARTLink_ProcessRx(void)
{
    uint16_t write_position;
    uint32_t dma_remaining;


    /* --------------------------------------------
     * RECOVER RECEIVE DMA AFTER A UART ERROR
     * -------------------------------------------- */

    if (rx_restart_pending != 0U)
    {
        if ((huart2.RxState == HAL_UART_STATE_READY) &&
            (huart2.hdmarx != NULL) &&
            (huart2.hdmarx->State == HAL_DMA_STATE_READY))
        {
            rx_dma_read_position = 0U;

            UARTLink_ResetParser();

            HAL_StatusTypeDef status =
                HAL_UART_Receive_DMA(
                    &huart2,
                    rx_dma_buffer,
                    UART_LINK_RX_DMA_SIZE
                );

            if (status == HAL_OK)
            {
                rx_restart_pending = 0U;
            }
            else
            {
                uart_link_dbg_rx_restart_failures++;
            }
        }

        return;
    }


    /* RX DMA must be active. */
    if ((huart2.hdmarx == NULL) ||
        (huart2.RxState != HAL_UART_STATE_BUSY_RX))
    {
        return;
    }


    /* --------------------------------------------
     * GET CURRENT DMA WRITE POSITION
     * -------------------------------------------- */

    dma_remaining = __HAL_DMA_GET_COUNTER(huart2.hdmarx);

    if (dma_remaining > UART_LINK_RX_DMA_SIZE)
    {
        return;
    }

    write_position =
        (uint16_t)(UART_LINK_RX_DMA_SIZE - dma_remaining);


    /* --------------------------------------------
     * PROCESS NEW DMA BYTES
     * -------------------------------------------- */

    while (rx_dma_read_position != write_position)
    {
        uint8_t received_byte =
            rx_dma_buffer[rx_dma_read_position];

        rx_dma_read_position++;

        if (rx_dma_read_position >= UART_LINK_RX_DMA_SIZE)
        {
            rx_dma_read_position = 0U;
        }

        uart_link_dbg_rx_bytes++;

        UARTLink_ParseByte(received_byte);
    }
}


/* ============================================================
 * MAIN LINK PROCESS
 *
 * Must be called repeatedly from the communication task.
 * ============================================================ */

void UARTLink_Process(void)
{
    if (initialized == 0U)
    {
        return;
    }

    UARTLink_ProcessRx();

    UARTLink_ProcessTx();
}


/* ============================================================
 * HAL TX COMPLETE CALLBACK FORWARDER
 *
 * Called from HAL_UART_TxCpltCallback().
 * ============================================================ */

void UARTLink_OnTxCompleteFromISR(
    UART_HandleTypeDef *huart
)
{
    if ((huart != NULL) && (huart->Instance == USART2))
    {
        tx_complete_pending = 1U;
    }
}


/* ============================================================
 * HAL UART ERROR CALLBACK FORWARDER
 *
 * Called from the existing HAL_UART_ErrorCallback().
 * ============================================================ */


void UARTLink_OnUartErrorFromISR(
    UART_HandleTypeDef *huart
)
{
    if ((huart == NULL) || (huart->Instance != USART2))
    {
        return;
    }

    uart_link_dbg_uart_errors++;

    /*
     * Request RX recovery only if the RX DMA transfer
     * has actually stopped.
     *
     * A TX DMA error must not interrupt healthy RX DMA.
     */
    if ((huart->hdmarx != NULL) &&
        ((huart->RxState == HAL_UART_STATE_READY) ||
         (huart->hdmarx->State == HAL_DMA_STATE_READY)))
    {
        rx_restart_pending = 1U;
    }

    /*
     * Detect a failed TX DMA transfer.
     */
    if ((tx_active != 0U) &&
        (huart->hdmatx != NULL) &&
        (huart->hdmatx->State == HAL_DMA_STATE_READY))
    {
        tx_error_pending = 1U;
    }
}

