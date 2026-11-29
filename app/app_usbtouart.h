/**
 ******************************************************************************
 * @file    app_usbtouart.h
 * @brief   USB CDC <-> USART1 transparent bridge.
 *
 *          Call app_usbtouart_task() from the main loop. It is non-blocking
 *          and moves whatever bytes are available in either direction.
 *          The host's CDC line coding (baud rate, data bits, parity, stop
 *          bits) is applied to USART1 when it changes.
 *
 * @author  Tim
 * @date    2026-11-29
 ******************************************************************************
 */
#ifndef __APP_USBTOUART_H
#define __APP_USBTOUART_H

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Init. Call after bsp_uart_init() and bsp_usb_init(). ---- */
void app_usbtouart_init(void);

/* ---- Main-loop task. Never blocks. ---- */
void app_usbtouart_task(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_USBTOUART_H */

/* end of file */
