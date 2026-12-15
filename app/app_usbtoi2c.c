/**
 ******************************************************************************
 * @file    app_usbtoi2c.c
 * @brief   USB CDC <-> I2C1 bidirectional bridge between two boards.
 *
 *          Frame layout (64 bytes, little-endian CRC):
 *            [0]       LEN      0 .. 61
 *            [1..LEN]  DATA
 *            [..61]    padding 0
 *            [62..63]  CRC16-CCITT-FALSE over frame[0 .. LEN]
 *
 *          Master: every 5 ms it writes one frame to the slave address, then
 *          reads one frame back. If the read is NACKed because the slave has
 *          not re-armed listen mode yet, it retries once.
 *
 *          Slave : HAL listen mode. Address match arms RX (master write) or
 *          TX (master read) for 64 bytes; the app parses a completed RX
 *          frame, rebuilds the TX frame from its own CDC data, and re-arms
 *          listen mode when the HAL returns to READY.
 *
 *          Corrupted frames (CRC mismatch) are dropped; no retransmission.
 *
 * @author  Tim
 * @date    2026-12-15
 ******************************************************************************
 */
#include "app_usbtoi2c.h"
#include "bsp_i2c.h"
#include "bsp_gpio.h"
#include "bsp_systick.h"
#include "usbd_cdc_if.h"
#include <string.h>

#if USB_USE_CDC && (USB_APP_MODE == USB_APP_MODE_I2C)

#define I2C_FRAME_SIZE          64U
#define I2C_FRAME_PAYLOAD_MAX   (I2C_FRAME_SIZE - 4U)   /* LEN + SEQ + CRC16 */
#define I2C_POLL_MS             8U
#define I2C_XFER_TIMEOUT_MS     20U

static uint8_t  g_tx_frame[I2C_FRAME_SIZE];
static uint8_t  g_rx_frame[I2C_FRAME_SIZE];
static uint8_t  g_tx_seq;
static uint8_t  g_last_rx_seq;
static uint8_t  g_rx_seq_valid;

#if BSP_I2C_ROLE == BSP_I2C_ROLE_MASTER
static uint32_t g_last_poll_tick;
static uint8_t  g_master_tx_pending;  /* frame pulled from CDC, not yet sent */
#else
static uint8_t  g_busy_seen;
static uint32_t g_busy_since;
static uint8_t  g_tx_pending;   /* TX frame built but not yet acknowledged */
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
 *  Function: static uint8_t i2c_build_frame(uint8_t *frame)
 *  brief:    Pull up to 60 bytes from the local CDC RX ring into the TX
 *            frame: [0]=LEN, [1]=SEQ, [2..]=payload, [62..63]=CRC16 over
 *            LEN..payload. Returns the payload length.
 *============================================================================*/
static uint8_t i2c_build_frame(uint8_t *frame)
{
    uint16_t n;
    uint16_t crc;

    memset(frame, 0, I2C_FRAME_SIZE);
    n = CDC_Read(&frame[2], I2C_FRAME_PAYLOAD_MAX);
    frame[0] = (uint8_t)n;
    frame[1] = g_tx_seq++;

    crc = crc16_ccitt(frame, (uint16_t)(n + 2U));
    frame[I2C_FRAME_SIZE - 2U] = (uint8_t)(crc & 0xFFU);
    frame[I2C_FRAME_SIZE - 1U] = (uint8_t)(crc >> 8U);
    return (uint8_t)n;
}

/*==============================================================================
 *  Function: static void i2c_parse_frame(const uint8_t *frame)
 *  brief:    Validate a received frame and push its payload to the local
 *            CDC TX ring. Corrupted or empty frames are dropped.
 *============================================================================*/
static void i2c_parse_frame(const uint8_t *frame)
{
    uint16_t len;
    uint8_t  seq;
    uint16_t crc_rx;
    uint16_t crc_calc;

    len = frame[0];
    if (len > I2C_FRAME_PAYLOAD_MAX)
    {
        return;
    }

    crc_rx = (uint16_t)frame[I2C_FRAME_SIZE - 2U]
           | ((uint16_t)frame[I2C_FRAME_SIZE - 1U] << 8U);
    crc_calc = crc16_ccitt(frame, (uint16_t)(len + 2U));
    if (crc_rx != crc_calc)
    {
        return;
    }

    if (len == 0U)
    {
        return;
    }

    /* Drop a stale frame that the sender retransmitted (same SEQ). */
    seq = frame[1];
    if ((g_rx_seq_valid != 0U) && (seq == g_last_rx_seq))
    {
        return;
    }

    if (CDC_TxFree() >= len)
    {
        (void)CDC_Write(&frame[2], len);
        g_last_rx_seq  = seq;
        g_rx_seq_valid = 1U;
    }
}

/*==============================================================================
 *  Function: void app_usbtoi2c_init(void)
 *  brief:    On the slave board, enter listen mode with an empty TX frame.
 *            On the master board, seed the poll timer.
 *============================================================================*/
void app_usbtoi2c_init(void)
{
    g_tx_seq       = 0U;
    g_last_rx_seq  = 0U;
    g_rx_seq_valid = 0U;

#if BSP_I2C_ROLE == BSP_I2C_ROLE_SLAVE
    (void)i2c_build_frame(g_tx_frame);
    g_tx_pending = 0U;
    (void)bsp_i2c_slave_start(g_rx_frame, I2C_FRAME_SIZE,
                              g_tx_frame, I2C_FRAME_SIZE);
#else
    g_last_poll_tick    = bsp_get_tick();
    g_master_tx_pending = 0U;
#endif
}

/*==============================================================================
 *  Function: void app_usbtoi2c_task(void)
 *  brief:    Master: write the outgoing frame (retrying with the same SEQ if
 *            the bus errors) then read the slave frame.
 *            Slave : keep a pending TX frame until TX_DONE, so a failed master
 *            read does not discard it; re-arm listen mode when idle.
 *============================================================================*/
void app_usbtoi2c_task(void)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_MASTER
    uint32_t now = bsp_get_tick();
    uint8_t  attempt;
    int      wr_ok = 0;

    if ((uint32_t)(now - g_last_poll_tick) < I2C_POLL_MS)
    {
        return;
    }
    g_last_poll_tick = now;

    CDC_RxResume();

    /* Pull a new frame from CDC only after the previous one was acknowledged
       by the slave. If the write fails, the same frame (same SEQ) is kept and
       retried on the next poll, so no data is lost. */
    if (g_master_tx_pending == 0U)
    {
        (void)i2c_build_frame(g_tx_frame);
        g_master_tx_pending = 1U;
    }

    /* Retry the same frame (same SEQ) so a bus error does not drop it. */
    for (attempt = 0U; attempt < 2U; attempt++)
    {
        if (bsp_i2c_master_write(BSP_I2C_SLAVE_ADDR7, g_tx_frame,
                                 I2C_FRAME_SIZE, I2C_XFER_TIMEOUT_MS) == 0)
        {
            wr_ok = 1;
            break;
        }
        bsp_i2c_recover();            /* release a stuck SCL */
        HAL_Delay(5);
    }

    if (wr_ok != 0)
    {
        g_master_tx_pending = 0U;     /* slave received and ACKed the frame */

        /* Give the slave time to process STOP, rebuild its TX frame and
           re-arm listen mode before the read. */
        HAL_Delay(2);

        if (bsp_i2c_master_read(BSP_I2C_SLAVE_ADDR7, g_rx_frame,
                                I2C_FRAME_SIZE, I2C_XFER_TIMEOUT_MS) != 0)
        {
            /* The slave may still be recovering / re-arming listen mode. */
            HAL_Delay(5);
            if (bsp_i2c_master_read(BSP_I2C_SLAVE_ADDR7, g_rx_frame,
                                    I2C_FRAME_SIZE,
                                    I2C_XFER_TIMEOUT_MS) != 0)
            {
                bsp_i2c_recover();    /* release a stuck SCL */
                bsp_led_debug_off();
                CDC_Flush();
                return;
            }
        }
        i2c_parse_frame(g_rx_frame);
        bsp_led_debug_on();           /* debug LED on: link alive */
    }
    else
    {
        bsp_led_debug_off();          /* retry same frame on next poll */
    }

    CDC_Flush();
#else
    uint8_t events = bsp_i2c_slave_get_event();

    /* A completed read means the master consumed our pending TX frame. */
    if ((events & BSP_I2C_EVT_TX_DONE) != 0U)
    {
        g_tx_pending = 0U;
    }

    if ((events & BSP_I2C_EVT_RX_DONE) != 0U)
    {
        i2c_parse_frame(g_rx_frame);
        /* Build the next TX frame only if the previous one was consumed.
           Otherwise keep it so a failed master read can retry and get it. */
        if (g_tx_pending == 0U)
        {
            if (i2c_build_frame(g_tx_frame) > 0U)
            {
                g_tx_pending = 1U;
            }
        }
        bsp_led_debug_on();           /* debug LED on: master frame received */
    }

    if ((events & BSP_I2C_EVT_ERROR) != 0U)
    {
        bsp_i2c_recover();            /* clear SWRST left by HAL BERR handler */
    }

    /* If the master aborts mid-transfer and leaves us BUSY_TX/RX_LISTEN,
       HAL will never time out by itself. Recover after 4 ms. */
    if ((hi2c1.State == HAL_I2C_STATE_BUSY_TX_LISTEN) ||
        (hi2c1.State == HAL_I2C_STATE_BUSY_RX_LISTEN))
    {
        if (g_busy_seen == 0U)
        {
            g_busy_seen = 1U;
            g_busy_since = bsp_get_tick();
        }
        else if ((uint32_t)(bsp_get_tick() - g_busy_since) >= 4U)
        {
            bsp_i2c_recover();
            g_busy_seen = 0U;
        }
    }
    else
    {
        g_busy_seen = 0U;
    }

    /* HAL returns to READY after STOP; re-arm listen without rebuilding the
       TX frame (it was built on RX_DONE and must survive until the read). */
    if (hi2c1.State == HAL_I2C_STATE_READY)
    {
        CDC_RxResume();
        (void)bsp_i2c_slave_start(g_rx_frame, I2C_FRAME_SIZE,
                                  g_tx_frame, I2C_FRAME_SIZE);
    }

    CDC_Flush();
#endif
}

#endif /* USB_USE_CDC && (USB_APP_MODE == USB_APP_MODE_I2C) */

/* end of file */
