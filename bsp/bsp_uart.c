/**
 ******************************************************************************
 * @file    bsp_uart.c
 * @brief   F103 USART1 -- interrupt-driven TX/RX, a pure byte pipe.
 *
 *   Why a ring buffer is mandatory:
 *     RX -- bytes arrive at any time, while the main loop is busy doing FOC
 *           and has no time for them. Without a buffer the only option is
 *           blocking HAL_UART_Receive(), which requires the length up front
 *           and stalls the control loop while receiving.
 *     TX -- without a buffer, sending can only block: 64 bytes @115200
 *           takes 5.5ms.
 *
 *   The ring buffer is single-producer/single-consumer:
 *     RX: ISR writes tail, main loop reads head
 *     TX: main loop writes tail, ISR reads head
 *   Each side only touches its own pointer, so the data path needs no
 *   critical section. The only thing that must be atomic is the TX
 *   "start sending when idle" check, see bsp_uart_send().
 *
 *   WARNING: stm32f1xx_it.c must contain USART1_IRQHandler calling
 *     HAL_UART_IRQHandler(), otherwise the first byte received or sent
 *     jumps into Default_Handler and hangs forever.
 *
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#include "bsp_uart.h"
#include "stm32f1xx_ll_usart.h"
#include <stdio.h>
#include "stdint.h"

/*==============================================================================
 * Handle -- used by the HAL callbacks and by stm32f1xx_it.c
 *============================================================================*/
UART_HandleTypeDef huart1;

/*==============================================================================
 * Ring buffers: sizes must be powers of 2, a mask replaces modulo
 *============================================================================*/
#define RX_MASK  (BSP_UART_RX_SIZE - 1U)
#define TX_MASK  (BSP_UART_TX_SIZE - 1U)

/* Compile-time check: fail the build if the size isn't a power of 2,
   instead of discovering a miscalculated pointer at runtime */
typedef char rx_size_check[((BSP_UART_RX_SIZE & (BSP_UART_RX_SIZE - 1U)) == 0U) ? 1 : -1];
typedef char tx_size_check[((BSP_UART_TX_SIZE & (BSP_UART_TX_SIZE - 1U)) == 0U) ? 1 : -1];

/* ---- RX: ISR writes tail, main loop reads head ---- */
static uint8_t           g_rx_buf[BSP_UART_RX_SIZE];
static volatile uint16_t g_rx_head;
static volatile uint16_t g_rx_tail;
static uint8_t           g_rx_byte;          /* landing spot for HAL single-byte RX */

/* ---- TX: main loop writes tail, ISR reads head ---- */
static uint8_t           g_tx_buf[BSP_UART_TX_SIZE];
static volatile uint16_t g_tx_head;
static volatile uint16_t g_tx_tail;
static volatile uint8_t  g_tx_busy;          /* 1 = a byte is currently being sent */
static uint8_t           g_tx_byte;          /* byte in flight, HAL reads from here */

static bsp_uart_cb_t     g_rx_cb;

/* Line settings currently programmed into USART1. Windows sends
   SET_LINE_CODING on every port open, often with the same values; comparing
   against these avoids a needless UART re-init (and its transition glitch). */
static uint32_t          g_line_baud = BSP_UART_BAUD;
static uint8_t           g_line_format;
static uint8_t           g_line_parity;
static uint8_t           g_line_datatype = 8U;

/*==============================================================================
 *  Function: static uint8_t rx_push(uint8_t b)      -- interrupt context
 *  Return:   1 = stored, 0 = buffer full (new byte dropped)
 *============================================================================*/
static uint8_t rx_push(uint8_t b)
{
    uint16_t next = (uint16_t)((g_rx_tail + 1U) & RX_MASK);

    if (next == g_rx_head) {
        return 0U;                            /* full: drop the new byte, keep old data */
    }
    g_rx_buf[g_rx_tail] = b;
    g_rx_tail = next;
    return 1U;
}

/*==============================================================================
 *  Function: static void tx_kick(void)              -- interrupts must be off
 *  brief:    "Idle and queue non-empty -> start one byte". This is the only
 *            place TX is started.
 *
 *            Why it must be atomic: if the code between checking g_tx_busy and
 *            setting g_tx_busy is preempted, the preempting context also sees
 *            busy==0 and starts a transfer. Both call Transmit_IT; the second
 *            is rejected by the HAL with HAL_BUSY, but its byte was already
 *            dequeued -- a lost byte.
 *
 *            Why the caller disables interrupts instead of the function:
 *            TxCplt must do "clear busy + kick" as one step inside a single
 *            critical section. Otherwise a higher-priority interrupt could
 *            enqueue a new byte in between, leaving "queue non-empty, busy 0,
 *            nobody sending".
 *============================================================================*/
static void tx_kick(void)
{
    if ((g_tx_busy == 0U) && (g_tx_head != g_tx_tail)) {
        g_tx_busy = 1U;
        g_tx_byte = g_tx_buf[g_tx_head];
        g_tx_head = (uint16_t)((g_tx_head + 1U) & TX_MASK);
        (void)HAL_UART_Transmit_IT(&huart1, &g_tx_byte, 1U);
    }
}

/*==============================================================================
 *  Function: void bsp_uart_init(void)
 *============================================================================*/
void bsp_uart_init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = BSP_UART_BAUD;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        while (1) { }                         /* init failed, halt here */
    }

    g_rx_head = 0U;  g_rx_tail = 0U;
    g_tx_head = 0U;  g_tx_tail = 0U;
    g_tx_busy = 0U;
    g_rx_cb   = (bsp_uart_cb_t)0;

    /* UART is not on the real-time path: lowest priority, never preempt control code */
    HAL_NVIC_SetPriority(USART1_IRQn, 15, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    /* Arm continuous single-byte reception, one RxCplt callback per received byte */
    (void)HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1U);
}

/*==============================================================================
 *  Function: void bsp_uart_set_line_coding(uint32_t baud, uint8_t format,
 *                                          uint8_t parity, uint8_t datatype)
 *  brief:    Apply CDC ACM line coding to USART1. Called from the main loop.
 *
 *            Changing the line settings is inherently disruptive. Bytes
 *            already queued are given up to 50 ms to finish at the old
 *            settings; the remainder is discarded and the last character in
 *            the shift register is allowed to complete. Change the settings
 *            while both ends are idle if every byte must arrive intact.
 *============================================================================*/
void bsp_uart_set_line_coding(uint32_t baud, uint8_t format,
                              uint8_t parity, uint8_t datatype)
{
    uint32_t new_baud;
    uint8_t  new_format;
    uint8_t  new_parity;
    uint8_t  new_datatype;
    uint32_t primask;
    uint32_t start;

    new_baud = (baud < 1200U) ? 1200U
              : ((baud > 4000000U) ? 4000000U : baud);
    new_datatype = (datatype == 9U) ? 9U : 8U;
    new_parity = (parity == 1U) ? 1U : ((parity == 2U) ? 2U : 0U);
    new_format = (format == 2U) ? 2U : 0U;

    if ((new_baud == g_line_baud) && (new_format == g_line_format) &&
        (new_parity == g_line_parity) && (new_datatype == g_line_datatype)) {
        return;                       /* same settings: no re-init needed */
    }

    /* Fast path: only the baud rate changes. BRR can be written while the
       USART stays enabled, so the TX line never leaves its idle-high state
       and the peer does not see a spurious start bit. */
    if ((new_format == g_line_format) && (new_parity == g_line_parity) &&
        (new_datatype == g_line_datatype)) {
        /* Let bytes already queued finish at the old baud rate. */
        start = HAL_GetTick();
        while (((g_tx_busy != 0U) || (g_tx_head != g_tx_tail)) &&
               ((HAL_GetTick() - start) < 50U)) {
        }

        HAL_NVIC_DisableIRQ(USART1_IRQn);

        /* Do not change the divider in the middle of a character. */
        start = HAL_GetTick();
        while (((USART1->SR & USART_SR_TC) == 0U) &&
               ((HAL_GetTick() - start) < 20U)) {
        }

        /* Old-baud bytes still in the rings belong to the old settings. */
        primask = __get_PRIMASK();
        __disable_irq();
        g_rx_head = 0U;  g_rx_tail = 0U;
        g_tx_head = 0U;  g_tx_tail = 0U;
        g_tx_busy = 0U;
        __set_PRIMASK(primask);

        LL_USART_SetBaudRate(USART1, HAL_RCC_GetPCLK2Freq(), new_baud);
        huart1.Init.BaudRate = new_baud;
        g_line_baud = new_baud;

        HAL_NVIC_ClearPendingIRQ(USART1_IRQn);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
        return;
    }

    /* Slow path: word length, parity or stop bits change. The USART must be
       re-initialized, so hold TX high through the pin/clock gap. */

    /* Let bytes already queued finish at the old settings. The timeout keeps
       a slow baud from stalling the main loop; anything left is flushed. */
    start = HAL_GetTick();
    while (((g_tx_busy != 0U) || (g_tx_head != g_tx_tail)) &&
           ((HAL_GetTick() - start) < 50U)) {
    }

    /* Keep the UART interrupt out of the reconfiguration window. */
    HAL_NVIC_DisableIRQ(USART1_IRQn);

    /* Let the character currently in the shift register finish. Disabling the
       UART mid-character would put a truncated frame on the wire. */
    start = HAL_GetTick();
    while (((USART1->SR & USART_SR_TC) == 0U) &&
           ((HAL_GetTick() - start) < 20U)) {
    }

    /* Drop anything queued at the old line settings. */
    primask = __get_PRIMASK();
    __disable_irq();
    g_rx_head = 0U;  g_rx_tail = 0U;
    g_tx_head = 0U;  g_tx_tail = 0U;
    g_tx_busy = 0U;
    __set_PRIMASK(primask);

    (void)HAL_UART_DeInit(&huart1);

    /* HAL_UART_DeInit leaves PA9 floating. Drive it high during the gap so
       the peer does not see a false start bit; HAL_UART_Init below puts it
       back into alternate-function mode. */
    {
        GPIO_InitTypeDef gpio = {0};
        gpio.Pin   = GPIO_PIN_9;
        gpio.Mode  = GPIO_MODE_OUTPUT_PP;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOA, &gpio);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_9, GPIO_PIN_SET);
    }

    huart1.Init.BaudRate = new_baud;
    huart1.Init.WordLength = (new_datatype == 9U) ? UART_WORDLENGTH_9B
                                                  : UART_WORDLENGTH_8B;
    huart1.Init.StopBits = (new_format == 2U) ? UART_STOPBITS_2
                                              : UART_STOPBITS_1;
    if (new_parity == 1U) {
        huart1.Init.Parity = UART_PARITY_ODD;
    } else if (new_parity == 2U) {
        huart1.Init.Parity = UART_PARITY_EVEN;
    } else {
        huart1.Init.Parity = UART_PARITY_NONE;
    }
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart1) != HAL_OK) {
        /* Unsupported combination: fall back to the default 115200 8N1. */
        (void)HAL_UART_DeInit(&huart1);
        huart1.Init.BaudRate   = BSP_UART_BAUD;
        huart1.Init.WordLength = UART_WORDLENGTH_8B;
        huart1.Init.StopBits   = UART_STOPBITS_1;
        huart1.Init.Parity     = UART_PARITY_NONE;
        (void)HAL_UART_Init(&huart1);
        g_line_baud     = BSP_UART_BAUD;
        g_line_format   = 0U;
        g_line_parity   = 0U;
        g_line_datatype = 8U;
    } else {
        g_line_baud     = new_baud;
        g_line_format   = new_format;
        g_line_parity   = new_parity;
        g_line_datatype = new_datatype;
    }

    HAL_NVIC_SetPriority(USART1_IRQn, 15, 0);
    HAL_NVIC_ClearPendingIRQ(USART1_IRQn);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    (void)HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1U);
}

/*==============================================================================
 *  Function: uint16_t bsp_uart_send(const uint8_t *data, uint16_t len)
 *  brief:    Non-blocking enqueue. Returns the number of bytes really queued.
 *============================================================================*/
uint16_t bsp_uart_send(const uint8_t *data, uint16_t len)
{
    uint16_t queued = 0U;
    uint32_t primask;

    while (queued < len) {
        uint16_t next = (uint16_t)((g_tx_tail + 1U) & TX_MASK);

        if (next == g_tx_head) {
            break;                            /* buffer full, the rest doesn't fit */
        }
        g_tx_buf[g_tx_tail] = data[queued];
        g_tx_tail = next;
        queued++;
    }

    /* Queue is filled, kick it to see if sending can start. This step must be
       atomic, see tx_kick() for the reason. */
    primask = __get_PRIMASK();
    __disable_irq();
    tx_kick();
    __set_PRIMASK(primask);

    return queued;
}

/*==============================================================================
 *  Function: uint16_t bsp_uart_tx_free(void)
 *  brief:    Free slots in the TX buffer (one slot is always kept free, so
 *            the count starts from SIZE-1)
 *============================================================================*/
uint16_t bsp_uart_tx_free(void)
{
    return (uint16_t)((BSP_UART_TX_SIZE - 1U) - ((g_tx_tail - g_tx_head) & TX_MASK));
}

/*==============================================================================
 *  Function: uint16_t bsp_uart_available(void)
 *============================================================================*/
uint16_t bsp_uart_available(void)
{
    return (uint16_t)((g_rx_tail - g_rx_head) & RX_MASK);
}

/*==============================================================================
 *  Function: uint8_t bsp_uart_read(void)
 *  brief:    Take one byte. Returns 0 when the buffer is empty (check
 *            available() first)
 *============================================================================*/
uint8_t bsp_uart_read(void)
{
    uint8_t b = 0U;

    if (g_rx_head == g_rx_tail) {
        return 0U;                            /* empty */
    }
    b = g_rx_buf[g_rx_head];
    g_rx_head = (uint16_t)((g_rx_head + 1U) & RX_MASK);
    return b;
}

/*==============================================================================
 *  Function: void bsp_uart_reg_rx_cb(bsp_uart_cb_t cb)
 *============================================================================*/
void bsp_uart_reg_rx_cb(bsp_uart_cb_t cb)
{
    g_rx_cb = cb;
}

/*==============================================================================
 *  One byte received -- interrupt context. Advance the FIFO and re-arm.
 *============================================================================*/
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        (void)rx_push(g_rx_byte);             /* drop if full, never wait here */

        if (g_rx_cb != (bsp_uart_cb_t)0) {
            g_rx_cb();
        }

        (void)HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1U);   /* re-arm */
    }
}

/*==============================================================================
 *  One byte sent -- interrupt context. Clear busy, then kick again; if the
 *  queue is non-empty the transfer continues automatically.
 *
 *  "Clear busy + kick" must be done inside the same critical section. If they
 *  were split, a higher-priority interrupt (e.g. the 1ms TIM4) could enqueue a
 *  new byte at the moment busy is cleared and see busy still 1, so it doesn't
 *  start sending. By the time it returns, busy has been cleared to 0 -- the
 *  queue has data but nobody is sending, and TX stalls until the next
 *  bsp_uart_send() call. This window is only two or three instructions, but
 *  TIM4 fires a thousand times a second, so it gets hit within tens of
 *  seconds, showing up as "the UART occasionally stutters".
 *============================================================================*/
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        uint32_t primask = __get_PRIMASK();

        __disable_irq();
        g_tx_busy = 0U;                       /* the previous byte really is done */
        tx_kick();                            /* continue if the queue is non-empty */
        __set_PRIMASK(primask);
    }
}

/*==============================================================================
 *  UART error -- interrupt context. This callback is mandatory on the F1.
 *
 *  On an overrun error (ORE) (the main loop didn't read a byte in time), the
 *  HAL ends reception and does not re-arm. Without this callback the symptom
 *  is "the UART stops receiving forever after a while, but TX still works
 *  fine" -- very hard to track down. Here we clear the flag, re-arm, and
 *  recover automatically.
 *============================================================================*/
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        __HAL_UART_CLEAR_OREFLAG(huart);      /* on the F1, PE/FE/NE/ORE share one clear */
        huart->ErrorCode = HAL_UART_ERROR_NONE;

        if (huart->RxState == HAL_UART_STATE_READY) {
            (void)HAL_UART_Receive_IT(&huart1, &g_rx_byte, 1U);   /* re-arm */
        }
    }
}

/*==============================================================================
 *  printf redirection -- goes through the same TX ring buffer, so printf also
 *  "enqueues and returns", and only actually waits in the while loop below
 *  when the buffer is genuinely full.
 *
 *  WARNING: don't call printf from an interrupt: it spins while the buffer is full.
 *  WARNING: in MDK, tick Target -> Use MicroLIB, otherwise the link fails with
 *           errors about __stdout and friends. If you don't want printf, just
 *           delete the whole fputc; nothing else is affected.
 *============================================================================*/
int fputc(int ch, FILE *f)
{
    uint8_t c = (uint8_t)ch;

    (void)f;
    while (bsp_uart_send(&c, 1U) == 0U) {
        /* TX buffer full, wait for the interrupt to drain it. Worst case at
           115200 is 256 bytes ~= 22ms */
    }
    return ch;
}

/* end of file */
