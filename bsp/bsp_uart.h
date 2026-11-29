/**
 ******************************************************************************
 * @file    bsp_uart.h
 * @brief   F103 USART1 -- interrupt-driven TX/RX, a pure byte pipe.
 *          RX: interrupt -> ring buffer, main loop pulls with
 *              bsp_uart_available() / bsp_uart_read().
 *          TX: ring buffer -> interrupt, bsp_uart_send() only enqueues and
 *              returns immediately without blocking.
 *          printf redirection: fputc -> bsp_uart_send.
 *
 *          Pins and clocks are configured in HAL_UART_MspInit()
 *          (stm32f1xx_hal_msp.c):
 *          PA9 = USART1_TX, PA10 = USART1_RX.
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#ifndef __BSP_UART_H
#define __BSP_UART_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

/* ---- Buffer sizes, must be powers of 2 (a mask replaces modulo internally) ---- */
#define BSP_UART_RX_SIZE   512U
#define BSP_UART_TX_SIZE   512U

/* ---- Default baud rate ---- */
#define BSP_UART_BAUD      115200U

/* ---- RX callback: called in interrupt context. Only set flags / signal
        semaphores here, never block. ---- */
typedef void (*bsp_uart_cb_t)(void);

/* ---- init ---- */
void     bsp_uart_init(void);

/* ---- Send: non-blocking. Returns the number of bytes actually enqueued
        (less than len when the buffer is full) ---- */
uint16_t bsp_uart_send(const uint8_t *data, uint16_t len);

/* ---- How much free space is left in the TX buffer. Check before sending a
        whole frame and drop the frame if it doesn't fit, so a half frame never
        goes out and corrupts the protocol ---- */
uint16_t bsp_uart_tx_free(void);

/* ---- Receive: the main loop pulls from the internal buffer. Check
        available() first ---- */
uint16_t bsp_uart_available(void);
uint8_t  bsp_uart_read(void);          /* returns 0 when the buffer is empty */

/* ---- Callback once per received byte (optional) ---- */
void     bsp_uart_reg_rx_cb(bsp_uart_cb_t cb);

/* ---- Apply CDC ACM line coding to USART1. Call from the main loop, never
        from an ISR. format/parity/datatype use the CDC encoding:
        format 0 = 1 stop, 2 = 2 stop; parity 0 = none, 1 = odd, 2 = even;
        datatype 8 or 9 data bits. In-flight bytes are discarded. ---- */
void     bsp_uart_set_line_coding(uint32_t baud, uint8_t format,
                                  uint8_t parity, uint8_t datatype);

/* ---- Handle: used by USART1_IRQHandler in stm32f1xx_it.c ---- */
extern UART_HandleTypeDef huart1;

#endif /* __BSP_UART_H */

/* end of file */
