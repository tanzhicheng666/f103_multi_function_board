/**
 ******************************************************************************
 * @file    app_usbtospi.c
 * @brief   USB CDC <-> SPI2 bidirectional bridge between two boards.
 *
 *          Each board exposes a USB CDC virtual COM port. Data written to
 *          one COM port is packed into a 64-byte SPI frame and sent to the
 *          other board; the peer puts it back on its own CDC port.
 *
 *          Frame layout (64 bytes, little-endian CRC):
 *            [0]       LEN      0 .. 61
 *            [1..LEN]  DATA
 *            [..61]    padding 0
 *            [62..63]  CRC16-CCITT-FALSE over frame[0 .. LEN]
 *
 *          Master: every 2 ms it exchanges one full-duplex frame; the frame
 *          carries its own queued CDC data and receives the slave's frame.
 *          Slave : one transfer is armed at a time in interrupt mode; on
 *          completion it parses the received frame, builds the next one and
 *          re-arms.
 *
 *          If a frame is corrupted (CRC mismatch) it is dropped. There is
 *          no retransmission in this first version.
 *
 * @author  Tim
 * @date    2026-12-15
 ******************************************************************************
 */
#include "app_usbtospi.h"
#include "bsp_spi.h"
#include "bsp_systick.h"
#include "usbd_cdc_if.h"
#include <string.h>

#if USB_USE_CDC && (USB_APP_MODE == USB_APP_MODE_SPI)

#define SPI_FRAME_SIZE          64U
#define SPI_FRAME_PAYLOAD_MAX   (SPI_FRAME_SIZE - 3U)   /* LEN + CRC16 */
#define SPI_POLL_MS             2U
#define SPI_XFER_TIMEOUT_MS     10U

static uint8_t  g_tx_frame[SPI_FRAME_SIZE];
static uint8_t  g_rx_frame[SPI_FRAME_SIZE];

#if BSP_SPI_ROLE == BSP_SPI_ROLE_MASTER
static uint32_t g_last_poll_tick;
#endif

/*==============================================================================
 *  Function: static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
 *  brief:    CRC16-CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection.
 *============================================================================*/
static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t  bit;

    for (i = 0U; i < len; i++)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8U);
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 0x8000U) != 0U)
            {
                crc = (uint16_t)((crc << 1U) ^ 0x1021U);
            }
            else
            {
                crc = (uint16_t)(crc << 1U);
            }
        }
    }
    return crc;
}

/*==============================================================================
 *  Function: static void spi_build_frame(uint8_t *frame)
 *  brief:    Pull up to 61 bytes from the local CDC RX ring into the TX
 *            frame, pad with zeros, and append CRC16 over LEN + payload.
 *============================================================================*/
static void spi_build_frame(uint8_t *frame)
{
    uint16_t n;
    uint16_t crc;

    memset(frame, 0, SPI_FRAME_SIZE);
    n = CDC_Read(&frame[1], SPI_FRAME_PAYLOAD_MAX);
    frame[0] = (uint8_t)n;

    crc = crc16_ccitt(frame, (uint16_t)(n + 1U));
    frame[SPI_FRAME_SIZE - 2U] = (uint8_t)(crc & 0xFFU);
    frame[SPI_FRAME_SIZE - 1U] = (uint8_t)(crc >> 8U);
}

/*==============================================================================
 *  Function: static void spi_parse_frame(const uint8_t *frame)
 *  brief:    Validate a received frame and push its payload to the local
 *            CDC TX ring. Corrupted or empty frames are dropped.
 *============================================================================*/
static void spi_parse_frame(const uint8_t *frame)
{
    uint16_t len;
    uint16_t crc_rx;
    uint16_t crc_calc;

    len = frame[0];
    if (len > SPI_FRAME_PAYLOAD_MAX)
    {
        return;
    }

    crc_rx = (uint16_t)frame[SPI_FRAME_SIZE - 2U]
           | ((uint16_t)frame[SPI_FRAME_SIZE - 1U] << 8U);
    crc_calc = crc16_ccitt(frame, (uint16_t)(len + 1U));
    if (crc_rx != crc_calc)
    {
        return;
    }

    if ((len > 0U) && (CDC_TxFree() >= len))
    {
        (void)CDC_Write(&frame[1], len);
    }
}

/*==============================================================================
 *  Function: void app_usbtospi_init(void)
 *  brief:    Reset the bridge and, on the slave board, arm the first
 *            interrupt-driven frame.
 *============================================================================*/
void app_usbtospi_init(void)
{
#if BSP_SPI_ROLE == BSP_SPI_ROLE_SLAVE
    spi_build_frame(g_tx_frame);
    (void)bsp_spi_slave_arm(g_tx_frame, g_rx_frame, SPI_FRAME_SIZE);
#else
    g_last_poll_tick = bsp_get_tick();
#endif
}

/*==============================================================================
 *  Function: void app_usbtospi_task(void)
 *  brief:    Master: poll every 2 ms, exchange one full-duplex frame.
 *            Slave : wait for the armed transfer, parse it, re-arm.
 *============================================================================*/
void app_usbtospi_task(void)
{
#if BSP_SPI_ROLE == BSP_SPI_ROLE_MASTER
    uint32_t now = bsp_get_tick();

    if ((uint32_t)(now - g_last_poll_tick) < SPI_POLL_MS)
    {
        return;
    }
    g_last_poll_tick = now;

    spi_build_frame(g_tx_frame);
    CDC_RxResume();

    if (bsp_spi_transfer(g_tx_frame, g_rx_frame, SPI_FRAME_SIZE,
                         SPI_XFER_TIMEOUT_MS) == 0)
    {
        spi_parse_frame(g_rx_frame);
    }

    CDC_Flush();
#else
    if (bsp_spi_slave_done() != 0U)
    {
        spi_parse_frame(g_rx_frame);
    }

    if (hspi2.State == HAL_SPI_STATE_READY)
    {
        spi_build_frame(g_tx_frame);
        CDC_RxResume();
        (void)bsp_spi_slave_arm(g_tx_frame, g_rx_frame, SPI_FRAME_SIZE);
    }

    CDC_Flush();
#endif
}

#endif /* USB_USE_CDC && (USB_APP_MODE == USB_APP_MODE_SPI) */

/* end of file */
