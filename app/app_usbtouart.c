/**
 ******************************************************************************
 * @file    app_usbtouart.c
 * @brief   USB CDC <-> USART1 transparent bridge.
 *
 *          USB side: CDC ACM virtual COM port.
 *          UART side: the board's USART1 (PA9 = TX, PA10 = RX).
 *
 *          The main loop moves bytes in both directions; the USB ISR and the
 *          UART ISR only fill their own rings. Data is never copied in an
 *          interrupt.
 *
 *          The host's line coding is applied to USART1 from this task, not
 *          from the USB ISR. Changing it discards bytes in flight.
 *
 *          Flow control:
 *            CDC -> UART: only read from CDC when the UART TX ring has room.
 *            UART -> CDC: only read from UART when the CDC TX ring has room.
 *          When the CDC RX ring is nearly full, the CDC interface stops
 *          re-arming the OUT endpoint, so the host is throttled by NAK.
 *          The UART has no hardware flow control: if the host stops reading
 *          the COM port, the UART RX ring can still overflow.
 *
 * @author  Tim
 * @date    2026-11-29
 ******************************************************************************
 */
#include "app_usbtouart.h"
#include "usbd_cdc_if.h"
#include "bsp_uart.h"

#if USB_USE_CDC

#define USBTOUART_CHUNK_SIZE   64U

/*==============================================================================
 *  Function: void app_usbtouart_init(void)
 *  brief:    The rings belong to the CDC and UART layers, so there is no
 *            private state to reset here.
 *============================================================================*/
void app_usbtouart_init(void)
{
}

/*==============================================================================
 *  Function: void app_usbtouart_task(void)
 *  brief:    Apply a pending line coding change, then move available bytes in
 *            both directions. Called from the main loop; never blocks.
 *============================================================================*/
void app_usbtouart_task(void)
{
    USBD_CDC_LineCodingTypeDef line;
    uint8_t  buf[USBTOUART_CHUNK_SIZE];
    uint16_t n;
    uint16_t space;
    uint16_t i;

    /* The host changed the COM port settings: reconfigure USART1. This is
       done here, outside the USB interrupt, because HAL_UART_Init is slow. */
    if (CDC_TakeLineCodingChange(&line) != 0U)
    {
        bsp_uart_set_line_coding(line.bitrate, line.format,
                                 line.paritytype, line.datatype);
    }

    /* ---- CDC -> UART ---- */
    space = bsp_uart_tx_free();
    if (space > USBTOUART_CHUNK_SIZE)
    {
        space = USBTOUART_CHUNK_SIZE;
    }
    if (space > 0U)
    {
        n = CDC_Read(buf, space);
        if (n > 0U)
        {
            (void)bsp_uart_send(buf, n);
        }
    }

    /* The CDC RX ring may have drained enough to re-arm the OUT endpoint. */
    CDC_RxResume();

    /* ---- UART -> CDC ---- */
    n = bsp_uart_available();
    if (n > USBTOUART_CHUNK_SIZE)
    {
        n = USBTOUART_CHUNK_SIZE;
    }
    space = CDC_TxFree();
    if (n > space)
    {
        n = space;
    }
    for (i = 0U; i < n; i++)
    {
        buf[i] = bsp_uart_read();
    }
    if (n > 0U)
    {
        (void)CDC_Write(buf, n);
    }

    CDC_Flush();
}

#endif /* USB_USE_CDC */

/* end of file */
