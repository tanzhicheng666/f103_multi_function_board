/**
 ******************************************************************************
 * @file    app_mfb.c
 * @brief   MFB Studio command protocol application layer.
 *
 *          Pumps the USB CDC ring through the MFB frame parser, dispatches
 *          commands, runs the active mode task (UART bridge, I2C master /
 *          slave or SPI master / slave), and pushes UART / I2C / SPI events
 *          back to the host.
 *
 *          Runtime modes:
 *            UART: framed UART data commands over USB CDC <-> USART1
 *            I2C : master or slave selected by CMD_I2C_SET_ROLE
 *            SPI : master full-duplex transfer; slave CS-delimited frames
 *
 * @author  Tim
 * @date    2026-12-18
 ******************************************************************************
 */
#include "app_mfb.h"
#include "app_mfb_proto.h"
#include "bsp_i2c.h"
#include "bsp_uart.h"
#include "bsp_spi.h"
#include "bsp_systick.h"
#include "usbd_cdc_if.h"
#include <string.h>

#define MFB_I2C_XFER_TIMEOUT_MS     20U
#define MFB_I2C_SCAN_TIMEOUT_MS     5U
#define MFB_I2C_BUSY_TIMEOUT_MS     4U
#define MFB_SPI_XFER_TIMEOUT_MS     20U
#define MFB_SCAN_FIRST_ADDR         0x08U
#define MFB_SCAN_LAST_ADDR          0x77U
#define MFB_SCAN_BITMAP_BYTES       14U

/* ---- Global application state ---- */
static stc_mfb_parser g_parser;
static uint8_t  g_mode = MFB_MODE_UART;
static uint8_t  g_i2c_role = BSP_I2C_ROLE_MASTER;
static uint8_t  g_i2c_speed_code = MFB_I2C_SPEED_400K;
static uint8_t  g_i2c_own_addr7 = BSP_I2C_SLAVE_ADDR7;
static uint8_t  g_i2c_last_error;
static uint8_t  g_i2c_busy_seen;
static uint32_t g_i2c_busy_since;

/* ---- Slave buffers (64 bytes, per GUI requirement) ---- */
static uint8_t  g_slave_rx_buf[MFB_I2C_DATA_MAX];
static uint16_t g_slave_rx_len;
static uint8_t  g_slave_tx_buf[MFB_I2C_DATA_MAX];
static uint16_t g_slave_tx_len;

/* ---- SPI state ---- */
static uint8_t  g_spi_role = MFB_SPI_ROLE_MASTER;
static uint8_t  g_spi_mode;
static uint8_t  g_spi_presc = 4U;
static uint8_t  g_spi_firstbit;
static uint8_t  g_spi_slave_mode = MFB_SPI_SLAVE_MODE_REG;
static uint8_t  g_spi_last_error;
static uint8_t  g_spi_slave_rx_buf[MFB_SPI_DATA_MAX];
static uint16_t g_spi_slave_rx_len;
static uint8_t  g_spi_slave_tx_buf[MFB_SPI_DATA_MAX];
static uint16_t g_spi_slave_tx_len;

/* ---- CDC line coding (baud rate applies to USART1 in UART mode) ---- */
static USBD_CDC_LineCodingTypeDef g_line_coding;
static uint8_t  g_line_coding_valid;

/*==============================================================================
 *  Function: static void send_status(uint8_t cmd, uint8_t seq, uint8_t status)
 *============================================================================*/
static void send_status(uint8_t cmd, uint8_t seq, uint8_t status)
{
    uint8_t resp[1];

    resp[0] = status;
    mfb_proto_send_frame(cmd, seq, resp, 1U);
}

/*==============================================================================
 *  Function: static uint32_t i2c_speed_hz_from_code(uint8_t code)
 *============================================================================*/
static uint32_t i2c_speed_hz_from_code(uint8_t code)
{
    if (code == MFB_I2C_SPEED_100K)
    {
        return 100000U;
    }
    return 400000U;
}

/*==============================================================================
 *  Function: static void i2c_pad_slave_tx(uint16_t used_len)
 *  brief:    Fill bytes past the configured reply length with 0xFF so the
 *            slave always offers the full 64-byte TX buffer. The HAL listen
 *            driver sends tx_len bytes; if a master reads more than the
 *            configured reply, padding avoids SCL stretching / bus hang.
 *============================================================================*/
static void i2c_pad_slave_tx(uint16_t used_len)
{
    uint16_t i;

    for (i = used_len; i < MFB_I2C_DATA_MAX; i++)
    {
        g_slave_tx_buf[i] = 0xFFU;
    }
}

/*==============================================================================
 *  Function: static uint8_t i2c_ensure_default_tx(void)
 *  brief:    Slave TX buffer must never be empty (HAL needs Size > 0).
 *============================================================================*/
static void i2c_ensure_default_tx(void)
{
    if (g_slave_tx_len == 0U)
    {
        g_slave_tx_buf[0] = 0xFFU;
        g_slave_tx_len = 1U;
        i2c_pad_slave_tx(1U);
    }
}

/*==============================================================================
 *  Function: static void i2c_arm_slave(void)
 *  brief:    Enter listen mode with the current RX/TX buffers.
 *============================================================================*/
static void i2c_arm_slave(void)
{
    i2c_ensure_default_tx();
    (void)bsp_i2c_slave_start(g_slave_rx_buf, MFB_I2C_DATA_MAX);
}

/*==============================================================================
 *  Function: static void i2c_send_event(uint8_t event, const uint8_t *data,
 *                                       uint8_t len)
 *  brief:    Payload: [event][addr7][len][data...]
 *============================================================================*/
static void i2c_send_event(uint8_t event, const uint8_t *data, uint8_t len)
{
    uint8_t payload[MFB_PROTO_MAX_PAYLOAD];

    if (len > MFB_I2C_DATA_MAX)
    {
        len = (uint8_t)MFB_I2C_DATA_MAX;
    }
    if ((len > 0U) && (data == NULL))
    {
        len = 0U;
    }
    payload[0] = event;
    payload[1] = g_i2c_own_addr7;
    payload[2] = len;
    if (len > 0U)
    {
        memcpy(&payload[3], data, len);
    }
    mfb_proto_send_frame(MFB_CMD_I2C_EVENT, 0U, payload, (uint8_t)(3U + len));
}

/*==============================================================================
 *  Function: static void spi_ensure_default_tx(void)
 *  brief:    Slave reply buffer must never be empty.
 *============================================================================*/
static void spi_ensure_default_tx(void)
{
    if (g_spi_slave_tx_len == 0U)
    {
        memset(g_spi_slave_tx_buf, 0xFF, sizeof(g_spi_slave_tx_buf));
        g_spi_slave_tx_len = 1U;
    }
}

/*==============================================================================
 *  Function: static void spi_arm_slave(void)
 *  brief:    Copy the reply buffer into the driver and start listening.
 *============================================================================*/
static void spi_arm_slave(void)
{
    spi_ensure_default_tx();
    (void)bsp_spi_slave_start(g_spi_slave_tx_buf, g_spi_slave_tx_len);
}

/*==============================================================================
 *  Function: static void spi_send_event(uint8_t event, const uint8_t *data,
 *                                       uint8_t len)
 *  brief:    Payload: [event][len][data...]
 *============================================================================*/
static void spi_send_event(uint8_t event, const uint8_t *data, uint8_t len)
{
    uint8_t payload[MFB_PROTO_MAX_PAYLOAD];

    if (len > MFB_SPI_DATA_MAX)
    {
        len = (uint8_t)MFB_SPI_DATA_MAX;
    }
    if ((len > 0U) && (data == NULL))
    {
        len = 0U;
    }
    payload[0] = event;
    payload[1] = len;
    if (len > 0U)
    {
        memcpy(&payload[2], data, len);
    }
    mfb_proto_send_frame(MFB_CMD_SPI_EVENT, 0U, payload, (uint8_t)(2U + len));
}

/*==============================================================================
 *  Function: static uint8_t app_mfb_enter_mode(uint8_t mode)
 *============================================================================*/
static uint8_t app_mfb_enter_mode(uint8_t mode)
{
    if (mode == g_mode)
    {
        return MFB_STATUS_OK;
    }

    if (g_mode == MFB_MODE_I2C)
    {
        bsp_i2c_deinit();
    }
    if (g_mode == MFB_MODE_SPI)
    {
        bsp_spi_deinit();
    }

    if (mode == MFB_MODE_UART)
    {
        bsp_uart_init();
        if (g_line_coding_valid != 0U)
        {
            bsp_uart_set_line_coding(g_line_coding.bitrate,
                                     g_line_coding.format,
                                     g_line_coding.paritytype,
                                     g_line_coding.datatype);
        }
    }
    else if (mode == MFB_MODE_I2C)
    {
        i2c_ensure_default_tx();
        if (bsp_i2c_configure(g_i2c_role,
                              i2c_speed_hz_from_code(g_i2c_speed_code),
                              g_i2c_own_addr7) != 0)
        {
            g_i2c_last_error = bsp_i2c_get_last_error();
            return g_i2c_last_error;
        }
        g_i2c_last_error = MFB_STATUS_OK;
        g_i2c_busy_seen = 0U;
        g_slave_rx_len = 0U;
        if (g_i2c_role == MFB_I2C_ROLE_SLAVE)
        {
            i2c_arm_slave();
        }
    }
    else if (mode == MFB_MODE_SPI)
    {
        if (bsp_spi_configure(g_spi_role, g_spi_mode, g_spi_presc,
                              g_spi_firstbit) != 0)
        {
            g_spi_last_error = bsp_spi_get_last_error();
            return g_spi_last_error;
        }
        g_spi_last_error = MFB_STATUS_OK;
        g_spi_slave_rx_len = 0U;
        if (g_spi_role == MFB_SPI_ROLE_SLAVE)
        {
            (void)bsp_spi_slave_set_mode(g_spi_slave_mode);
            spi_arm_slave();
        }
    }
    else
    {
        return MFB_STATUS_INVALID_PARAM;
    }

    g_mode = mode;
    return MFB_STATUS_OK;
}

/*==============================================================================
 *  Command handlers
 *============================================================================*/
static void handle_sys_get_info(uint8_t seq)
{
    uint8_t resp[10];

    resp[0] = MFB_STATUS_OK;
    resp[1] = MFB_PROTO_VERSION;
    resp[2] = MFB_FW_VER_MAJOR;
    resp[3] = MFB_FW_VER_MINOR;
    resp[4] = g_mode;
    resp[5] = MFB_CAPABILITY_MASK;
    resp[6] = g_i2c_role;
    resp[7] = g_i2c_speed_code;
    resp[8] = g_i2c_own_addr7;
    resp[9] = MFB_FW_VER_PATCH;
    mfb_proto_send_frame(MFB_CMD_SYS_GET_INFO, seq, resp, 10U);
}

static void handle_mode_set(uint8_t seq, const uint8_t *payload, uint8_t len)
{
    uint8_t status;

    if (len < 1U)
    {
        send_status(MFB_CMD_MODE_SET, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    status = app_mfb_enter_mode(payload[0]);
    send_status(MFB_CMD_MODE_SET, seq, status);
}

static void handle_i2c_get_state(uint8_t seq)
{
    uint8_t resp[7];
    uint8_t listening;

    listening = 0U;
    if (g_i2c_role == MFB_I2C_ROLE_SLAVE)
    {
        if ((hi2c1.State == HAL_I2C_STATE_LISTEN) ||
            (hi2c1.State == HAL_I2C_STATE_BUSY_TX_LISTEN) ||
            (hi2c1.State == HAL_I2C_STATE_BUSY_RX_LISTEN))
        {
            listening = 1U;
        }
    }
    resp[0] = MFB_STATUS_OK;
    resp[1] = g_i2c_role;
    resp[2] = g_i2c_speed_code;
    resp[3] = g_i2c_own_addr7;
    resp[4] = 0U;                 /* addressing mode: 7-bit */
    resp[5] = listening;
    resp[6] = g_i2c_last_error;
    mfb_proto_send_frame(MFB_CMD_I2C_GET_STATE, seq, resp, 7U);
}

static void handle_i2c_set_role(uint8_t seq, const uint8_t *payload,
                                uint8_t len)
{
    uint8_t role;
    uint8_t status;

    if (len < 1U)
    {
        send_status(MFB_CMD_I2C_SET_ROLE, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    role = payload[0];
    if ((role != MFB_I2C_ROLE_MASTER) && (role != MFB_I2C_ROLE_SLAVE))
    {
        send_status(MFB_CMD_I2C_SET_ROLE, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    /* Same role: keep the running listener / bus state, no DeInit/Init
       (re-init while listening disturbs the bus, BUG-002). */
    if (role == g_i2c_role)
    {
        send_status(MFB_CMD_I2C_SET_ROLE, seq, MFB_STATUS_OK);
        return;
    }

    if (bsp_i2c_configure(role, i2c_speed_hz_from_code(g_i2c_speed_code),
                          g_i2c_own_addr7) != 0)
    {
        g_i2c_last_error = bsp_i2c_get_last_error();
        send_status(MFB_CMD_I2C_SET_ROLE, seq, g_i2c_last_error);
        return;
    }

    g_i2c_role = role;
    g_i2c_last_error = MFB_STATUS_OK;
    g_i2c_busy_seen = 0U;
    g_slave_rx_len = 0U;
    status = MFB_STATUS_OK;
    if (role == MFB_I2C_ROLE_SLAVE)
    {
        /* Entering slave role starts with a clean 0xFF register file. */
        memset(g_slave_tx_buf, 0xFF, sizeof(g_slave_tx_buf));
        g_slave_tx_len = 1U;
        (void)bsp_i2c_slave_update_tx(g_slave_tx_buf, 1U);
        i2c_ensure_default_tx();
        if (bsp_i2c_slave_start(g_slave_rx_buf, MFB_I2C_DATA_MAX) != 0)
        {
            status = MFB_STATUS_BUS_ERROR;
        }
    }
    send_status(MFB_CMD_I2C_SET_ROLE, seq, status);
}

static void handle_i2c_set_config(uint8_t seq, const uint8_t *payload,
                                  uint8_t len)
{
    uint8_t speed_code;
    uint8_t own_addr;
    uint8_t addr_mode;

    if (len < 3U)
    {
        send_status(MFB_CMD_I2C_SET_CONFIG, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    speed_code = payload[0];
    own_addr = payload[1];
    addr_mode = payload[2];
    if ((speed_code > MFB_I2C_SPEED_400K) ||
        (own_addr < MFB_SCAN_FIRST_ADDR) || (own_addr > MFB_SCAN_LAST_ADDR) ||
        (addr_mode != 0U))
    {
        send_status(MFB_CMD_I2C_SET_CONFIG, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    /* Same speed and address: nothing to reconfigure (BUG-002). */
    if ((speed_code == g_i2c_speed_code) && (own_addr == g_i2c_own_addr7))
    {
        send_status(MFB_CMD_I2C_SET_CONFIG, seq, MFB_STATUS_OK);
        return;
    }

    if (bsp_i2c_configure(g_i2c_role, i2c_speed_hz_from_code(speed_code),
                          own_addr) != 0)
    {
        g_i2c_last_error = bsp_i2c_get_last_error();
        send_status(MFB_CMD_I2C_SET_CONFIG, seq, g_i2c_last_error);
        return;
    }

    g_i2c_speed_code = speed_code;
    g_i2c_own_addr7 = own_addr;
    g_i2c_last_error = MFB_STATUS_OK;
    g_i2c_busy_seen = 0U;
    g_slave_rx_len = 0U;
    if (g_i2c_role == MFB_I2C_ROLE_SLAVE)
    {
        i2c_arm_slave();
    }
    send_status(MFB_CMD_I2C_SET_CONFIG, seq, MFB_STATUS_OK);
}

static void handle_i2c_scan(uint8_t seq, const uint8_t *payload, uint8_t len)
{
    uint8_t resp[1U + MFB_SCAN_BITMAP_BYTES];
    uint8_t start;
    uint8_t end;
    uint8_t addr;
    uint8_t bitmap_index;
    uint8_t bit_index;

    if (len < 2U)
    {
        send_status(MFB_CMD_I2C_SCAN, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    if (g_i2c_role != MFB_I2C_ROLE_MASTER)
    {
        send_status(MFB_CMD_I2C_SCAN, seq, MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    start = payload[0];
    end = payload[1];
    if ((start < MFB_SCAN_FIRST_ADDR) || (end > MFB_SCAN_LAST_ADDR) ||
        (start > end))
    {
        send_status(MFB_CMD_I2C_SCAN, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }

    bsp_i2c_master_prepare();

    resp[0] = MFB_STATUS_OK;
    memset(&resp[1], 0, MFB_SCAN_BITMAP_BYTES);

    for (addr = start; addr <= end; addr++)
    {
        if (addr == 0xFFU)
        {
            break;
        }
        if (HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)((uint16_t)addr << 1),
                                  1U, MFB_I2C_SCAN_TIMEOUT_MS) == HAL_OK)
        {
            bitmap_index = (uint8_t)((addr - MFB_SCAN_FIRST_ADDR) >> 3);
            bit_index = (uint8_t)((addr - MFB_SCAN_FIRST_ADDR) & 0x07U);
            resp[1U + bitmap_index] |= (uint8_t)(1U << bit_index);
        }
        if (hi2c1.State != HAL_I2C_STATE_READY)
        {
            bsp_i2c_recover();
        }
    }

    mfb_proto_send_frame(MFB_CMD_I2C_SCAN, seq, resp,
                         (uint8_t)(1U + MFB_SCAN_BITMAP_BYTES));
}

static void handle_i2c_master_write(uint8_t seq, const uint8_t *payload,
                                   uint8_t len)
{
    uint8_t addr;
    uint16_t data_len;
    uint8_t status;

    if (len < 2U)
    {
        send_status(MFB_CMD_I2C_MASTER_WRITE, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    if (g_i2c_role != MFB_I2C_ROLE_MASTER)
    {
        send_status(MFB_CMD_I2C_MASTER_WRITE, seq,
                    MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    addr = payload[0];
    data_len = (uint16_t)(len - 1U);
    if ((addr > 0x7FU) || (data_len > MFB_I2C_DATA_MAX))
    {
        send_status(MFB_CMD_I2C_MASTER_WRITE, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }

    if (bsp_i2c_master_write(addr, &payload[1], data_len,
                             MFB_I2C_XFER_TIMEOUT_MS) != 0)
    {
        status = bsp_i2c_get_last_error();
        g_i2c_last_error = status;
    }
    else
    {
        status = MFB_STATUS_OK;
        g_i2c_last_error = MFB_STATUS_OK;
    }
    send_status(MFB_CMD_I2C_MASTER_WRITE, seq, status);
}

static void handle_i2c_master_read(uint8_t seq, const uint8_t *payload,
                                  uint8_t len)
{
    uint8_t addr;
    uint8_t read_len;
    uint8_t data[MFB_I2C_DATA_MAX];
    uint8_t resp[1U + MFB_I2C_DATA_MAX];
    uint8_t status;

    if (len < 2U)
    {
        send_status(MFB_CMD_I2C_MASTER_READ, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    if (g_i2c_role != MFB_I2C_ROLE_MASTER)
    {
        send_status(MFB_CMD_I2C_MASTER_READ, seq, MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    addr = payload[0];
    read_len = payload[1];
    if ((addr > 0x7FU) || (read_len == 0U) || (read_len > MFB_I2C_DATA_MAX))
    {
        send_status(MFB_CMD_I2C_MASTER_READ, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }

    if (bsp_i2c_master_read(addr, data, read_len,
                            MFB_I2C_XFER_TIMEOUT_MS) != 0)
    {
        status = bsp_i2c_get_last_error();
        g_i2c_last_error = status;
        send_status(MFB_CMD_I2C_MASTER_READ, seq, status);
        return;
    }

    g_i2c_last_error = MFB_STATUS_OK;
    resp[0] = MFB_STATUS_OK;
    memcpy(&resp[1], data, read_len);
    mfb_proto_send_frame(MFB_CMD_I2C_MASTER_READ, seq, resp,
                         (uint8_t)(1U + read_len));
}

static void handle_i2c_master_wr_read(uint8_t seq, const uint8_t *payload,
                                     uint8_t len)
{
    uint8_t addr;
    uint8_t write_len;
    uint8_t read_len;
    uint8_t data[MFB_I2C_DATA_MAX];
    uint8_t resp[1U + MFB_I2C_DATA_MAX];
    uint8_t status;

    if (len < 3U)
    {
        send_status(MFB_CMD_I2C_MASTER_WR_READ, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    if (g_i2c_role != MFB_I2C_ROLE_MASTER)
    {
        send_status(MFB_CMD_I2C_MASTER_WR_READ, seq,
                    MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    addr = payload[0];
    write_len = payload[1];
    read_len = payload[2];
    /* Write phase is 1 or 2 bytes (opaque to the master; MFB slave: 8-bit
       pointer + optional data byte) and always uses a repeated start;
       longer writes are not supported. */
    if ((addr > 0x7FU) || (write_len == 0U) || (write_len > 2U) ||
        (read_len == 0U) || (read_len > MFB_I2C_DATA_MAX) ||
        (len < (uint8_t)(3U + write_len)))
    {
        send_status(MFB_CMD_I2C_MASTER_WR_READ, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }

    if (bsp_i2c_master_write_read(addr, &payload[3], write_len, data,
                                  read_len, MFB_I2C_XFER_TIMEOUT_MS) != 0)
    {
        status = bsp_i2c_get_last_error();
        g_i2c_last_error = status;
        send_status(MFB_CMD_I2C_MASTER_WR_READ, seq, status);
        return;
    }

    g_i2c_last_error = MFB_STATUS_OK;
    resp[0] = MFB_STATUS_OK;
    memcpy(&resp[1], data, read_len);
    mfb_proto_send_frame(MFB_CMD_I2C_MASTER_WR_READ, seq, resp,
                         (uint8_t)(1U + read_len));
}

static void handle_i2c_slave_set_tx(uint8_t seq, const uint8_t *payload,
                                   uint8_t len)
{
    uint8_t resp[2];

    if (g_i2c_role != MFB_I2C_ROLE_SLAVE)
    {
        send_status(MFB_CMD_I2C_SLAVE_SET_TX, seq,
                    MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    if ((len == 0U) || (len > MFB_I2C_DATA_MAX))
    {
        send_status(MFB_CMD_I2C_SLAVE_SET_TX, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }

    memcpy(g_slave_tx_buf, payload, len);
    g_slave_tx_len = len;
    i2c_pad_slave_tx(g_slave_tx_len);
    (void)bsp_i2c_slave_update_tx(g_slave_tx_buf, MFB_I2C_DATA_MAX);

    resp[0] = MFB_STATUS_OK;
    resp[1] = len;
    mfb_proto_send_frame(MFB_CMD_I2C_SLAVE_SET_TX, seq, resp, 2U);
}

static void handle_i2c_slave_clear_rx(uint8_t seq)
{
    g_slave_rx_len = 0U;
    send_status(MFB_CMD_I2C_SLAVE_CLEAR_RX, seq, MFB_STATUS_OK);
}

static void handle_i2c_slave_set_mem(uint8_t seq, const uint8_t *payload,
                                     uint8_t len)
{
    uint8_t offset;
    uint16_t data_len;
    uint8_t resp[3];

    if (g_i2c_role != MFB_I2C_ROLE_SLAVE)
    {
        send_status(MFB_CMD_I2C_SLAVE_SET_MEM, seq,
                    MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    if (len < 2U)
    {
        send_status(MFB_CMD_I2C_SLAVE_SET_MEM, seq,
                    MFB_STATUS_INVALID_PARAM);
        return;
    }
    offset = payload[0];
    data_len = (uint16_t)(len - 1U);
    if ((offset >= MFB_SLAVE_MEM_SIZE) ||
        (((uint32_t)offset + (uint32_t)data_len) > MFB_SLAVE_MEM_SIZE))
    {
        send_status(MFB_CMD_I2C_SLAVE_SET_MEM, seq,
                    MFB_STATUS_INVALID_PARAM);
        return;
    }
    if (bsp_i2c_slave_set_mem(offset, &payload[1], data_len) != 0)
    {
        send_status(MFB_CMD_I2C_SLAVE_SET_MEM, seq, bsp_i2c_get_last_error());
        return;
    }
    memcpy(&g_slave_tx_buf[offset], &payload[1], data_len);

    resp[0] = MFB_STATUS_OK;
    resp[1] = offset;
    resp[2] = (uint8_t)data_len;
    mfb_proto_send_frame(MFB_CMD_I2C_SLAVE_SET_MEM, seq, resp, 3U);
}

static void handle_i2c_slave_get_mem(uint8_t seq)
{
    uint8_t resp[1U + MFB_SLAVE_MEM_SIZE];

    resp[0] = MFB_STATUS_OK;
    bsp_i2c_slave_copy_mem(&resp[1]);
    mfb_proto_send_frame(MFB_CMD_I2C_SLAVE_GET_MEM, seq, resp,
                         (uint8_t)(1U + MFB_SLAVE_MEM_SIZE));
}

static void handle_i2c_get_rx(uint8_t seq)
{
    uint8_t resp[2U + MFB_I2C_DATA_MAX];
    uint8_t count;

    count = (uint8_t)g_slave_rx_len;
    if (count > MFB_I2C_DATA_MAX)
    {
        count = (uint8_t)MFB_I2C_DATA_MAX;
    }
    resp[0] = MFB_STATUS_OK;
    resp[1] = count;
    if (count > 0U)
    {
        memcpy(&resp[2], g_slave_rx_buf, count);
    }
    mfb_proto_send_frame(MFB_CMD_I2C_GET_RX, seq, resp, (uint8_t)(2U + count));
}

static void handle_spi_get_state(uint8_t seq)
{
    uint8_t resp[8];
    uint8_t armed;

    armed = 0U;
    if (g_spi_role == MFB_SPI_ROLE_SLAVE)
    {
        armed = bsp_spi_slave_is_armed();
    }
    resp[0] = MFB_STATUS_OK;
    resp[1] = g_spi_role;
    resp[2] = g_spi_mode;
    resp[3] = g_spi_presc;
    resp[4] = g_spi_firstbit;
    resp[5] = armed;
    resp[6] = g_spi_last_error;
    resp[7] = g_spi_slave_mode;
    mfb_proto_send_frame(MFB_CMD_SPI_GET_STATE, seq, resp, 8U);
}

static void handle_spi_set_role(uint8_t seq, const uint8_t *payload,
                                uint8_t len)
{
    uint8_t role;
    uint8_t status;

    if (len < 1U)
    {
        send_status(MFB_CMD_SPI_SET_ROLE, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    role = payload[0];
    if ((role != MFB_SPI_ROLE_MASTER) && (role != MFB_SPI_ROLE_SLAVE))
    {
        send_status(MFB_CMD_SPI_SET_ROLE, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }

    if (bsp_spi_configure(role, g_spi_mode, g_spi_presc,
                          g_spi_firstbit) != 0)
    {
        g_spi_last_error = bsp_spi_get_last_error();
        send_status(MFB_CMD_SPI_SET_ROLE, seq, g_spi_last_error);
        return;
    }

    g_spi_role = role;
    g_spi_last_error = MFB_STATUS_OK;
    g_spi_slave_rx_len = 0U;
    status = MFB_STATUS_OK;
    if (role == MFB_SPI_ROLE_SLAVE)
    {
        /* Entering slave role starts with a clean 0xFF register file. */
        memset(g_spi_slave_tx_buf, 0xFF, sizeof(g_spi_slave_tx_buf));
        g_spi_slave_tx_len = 1U;
        (void)bsp_spi_slave_set_mem(0U, g_spi_slave_tx_buf, MFB_SLAVE_MEM_SIZE);
        spi_ensure_default_tx();
        (void)bsp_spi_slave_set_mode(g_spi_slave_mode);
        if (bsp_spi_slave_start(g_spi_slave_tx_buf, g_spi_slave_tx_len) != 0)
        {
            status = bsp_spi_get_last_error();
        }
    }
    send_status(MFB_CMD_SPI_SET_ROLE, seq, status);
}

static void handle_spi_set_config(uint8_t seq, const uint8_t *payload,
                                  uint8_t len)
{
    uint8_t mode;
    uint8_t presc;
    uint8_t firstbit;

    if (len < 3U)
    {
        send_status(MFB_CMD_SPI_SET_CONFIG, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    mode = payload[0];
    presc = payload[1];
    firstbit = payload[2];
    if ((mode > BSP_SPI_MODE_3) || (presc >= BSP_SPI_PRESC_COUNT) ||
        (firstbit > BSP_SPI_FIRSTBIT_LSB))
    {
        send_status(MFB_CMD_SPI_SET_CONFIG, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }

    if (bsp_spi_configure(g_spi_role, mode, presc, firstbit) != 0)
    {
        g_spi_last_error = bsp_spi_get_last_error();
        send_status(MFB_CMD_SPI_SET_CONFIG, seq, g_spi_last_error);
        return;
    }

    g_spi_mode = mode;
    g_spi_presc = presc;
    g_spi_firstbit = firstbit;
    g_spi_last_error = MFB_STATUS_OK;
    g_spi_slave_rx_len = 0U;
    if (g_spi_role == MFB_SPI_ROLE_SLAVE)
    {
        spi_arm_slave();
    }
    send_status(MFB_CMD_SPI_SET_CONFIG, seq, MFB_STATUS_OK);
}

static void handle_spi_master_xfer(uint8_t seq, const uint8_t *payload,
                                   uint8_t len)
{
    uint8_t data[MFB_SPI_DATA_MAX];
    uint8_t resp[1U + MFB_SPI_DATA_MAX];
    uint8_t status;

    if (g_spi_role != MFB_SPI_ROLE_MASTER)
    {
        send_status(MFB_CMD_SPI_MASTER_XFER, seq,
                    MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    if ((len == 0U) || (len > MFB_SPI_DATA_MAX))
    {
        send_status(MFB_CMD_SPI_MASTER_XFER, seq,
                    MFB_STATUS_INVALID_PARAM);
        return;
    }

    if (bsp_spi_master_xfer(payload, data, len,
                            MFB_SPI_XFER_TIMEOUT_MS) != 0)
    {
        status = bsp_spi_get_last_error();
        g_spi_last_error = status;
        send_status(MFB_CMD_SPI_MASTER_XFER, seq, status);
        return;
    }

    g_spi_last_error = MFB_STATUS_OK;
    resp[0] = MFB_STATUS_OK;
    memcpy(&resp[1], data, len);
    mfb_proto_send_frame(MFB_CMD_SPI_MASTER_XFER, seq, resp,
                         (uint8_t)(1U + len));
}

static void handle_spi_slave_set_tx(uint8_t seq, const uint8_t *payload,
                                    uint8_t len)
{
    uint8_t resp[2];

    if (g_spi_role != MFB_SPI_ROLE_SLAVE)
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_TX, seq,
                    MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    if ((len == 0U) || (len > MFB_SPI_DATA_MAX))
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_TX, seq,
                    MFB_STATUS_INVALID_PARAM);
        return;
    }

    memcpy(g_spi_slave_tx_buf, payload, len);
    g_spi_slave_tx_len = len;
    (void)bsp_spi_slave_update_tx(g_spi_slave_tx_buf, len);

    resp[0] = MFB_STATUS_OK;
    resp[1] = len;
    mfb_proto_send_frame(MFB_CMD_SPI_SLAVE_SET_TX, seq, resp, 2U);
}

static void handle_spi_slave_clear_rx(uint8_t seq)
{
    g_spi_slave_rx_len = 0U;
    send_status(MFB_CMD_SPI_SLAVE_CLEAR_RX, seq, MFB_STATUS_OK);
}

static void handle_spi_get_rx(uint8_t seq)
{
    uint8_t resp[2U + MFB_SPI_DATA_MAX];
    uint8_t count;

    count = (uint8_t)g_spi_slave_rx_len;
    if (count > MFB_SPI_DATA_MAX)
    {
        count = (uint8_t)MFB_SPI_DATA_MAX;
    }
    resp[0] = MFB_STATUS_OK;
    resp[1] = count;
    if (count > 0U)
    {
        memcpy(&resp[2], g_spi_slave_rx_buf, count);
    }
    mfb_proto_send_frame(MFB_CMD_SPI_GET_RX, seq, resp, (uint8_t)(2U + count));
}

static void handle_spi_slave_set_mode(uint8_t seq, const uint8_t *payload,
                                      uint8_t len)
{
    uint8_t mode;

    if (g_spi_role != MFB_SPI_ROLE_SLAVE)
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_MODE, seq,
                    MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    if (len < 1U)
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_MODE, seq,
                    MFB_STATUS_INVALID_PARAM);
        return;
    }
    mode = payload[0];
    if ((mode != MFB_SPI_SLAVE_MODE_RAW) && (mode != MFB_SPI_SLAVE_MODE_REG))
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_MODE, seq,
                    MFB_STATUS_INVALID_PARAM);
        return;
    }
    if (bsp_spi_slave_set_mode(mode) != 0)
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_MODE, seq, bsp_spi_get_last_error());
        return;
    }
    g_spi_slave_mode = mode;
    g_spi_last_error = MFB_STATUS_OK;
    send_status(MFB_CMD_SPI_SLAVE_SET_MODE, seq, MFB_STATUS_OK);
}

static void handle_spi_slave_set_mem(uint8_t seq, const uint8_t *payload,
                                     uint8_t len)
{
    uint8_t offset;
    uint16_t data_len;
    uint8_t resp[3];

    if (g_spi_role != MFB_SPI_ROLE_SLAVE)
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_MEM, seq,
                    MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    if (len < 2U)
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_MEM, seq,
                    MFB_STATUS_INVALID_PARAM);
        return;
    }
    offset = payload[0];
    data_len = (uint16_t)(len - 1U);
    if ((offset >= MFB_SLAVE_MEM_SIZE) ||
        (((uint32_t)offset + (uint32_t)data_len) > MFB_SLAVE_MEM_SIZE))
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_MEM, seq,
                    MFB_STATUS_INVALID_PARAM);
        return;
    }
    if (bsp_spi_slave_set_mem(offset, &payload[1], data_len) != 0)
    {
        send_status(MFB_CMD_SPI_SLAVE_SET_MEM, seq,
                    bsp_spi_get_last_error());
        return;
    }
    memcpy(&g_spi_slave_tx_buf[offset], &payload[1], data_len);

    resp[0] = MFB_STATUS_OK;
    resp[1] = offset;
    resp[2] = (uint8_t)data_len;
    mfb_proto_send_frame(MFB_CMD_SPI_SLAVE_SET_MEM, seq, resp, 3U);
}

static void handle_spi_slave_get_mem(uint8_t seq)
{
    uint8_t resp[1U + MFB_SLAVE_MEM_SIZE];

    resp[0] = MFB_STATUS_OK;
    bsp_spi_slave_copy_mem(&resp[1]);
    mfb_proto_send_frame(MFB_CMD_SPI_SLAVE_GET_MEM, seq, resp,
                         (uint8_t)(1U + MFB_SLAVE_MEM_SIZE));
}

static void handle_uart_tx(uint8_t seq, const uint8_t *payload, uint8_t len)
{
    uint16_t sent;

    if (g_mode != MFB_MODE_UART)
    {
        send_status(MFB_CMD_UART_TX, seq, MFB_STATUS_STATE_NOT_ALLOWED);
        return;
    }
    if ((len == 0U) || (len > MFB_UART_DATA_MAX))
    {
        send_status(MFB_CMD_UART_TX, seq, MFB_STATUS_INVALID_PARAM);
        return;
    }
    sent = bsp_uart_send(payload, len);
    send_status(MFB_CMD_UART_TX, seq,
                (sent == len) ? MFB_STATUS_OK : MFB_STATUS_STATE_NOT_ALLOWED);
}

/*==============================================================================
 *  Function: static void dispatch_command(void)
 *  brief:    Called when mfb_proto_parse_byte() returns 1.
 *============================================================================*/
static void dispatch_command(void)
{
    uint8_t cmd = g_parser.cmd;
    uint8_t seq = g_parser.seq;
    uint8_t len = g_parser.len;
    const uint8_t *payload = g_parser.payload;

    if (cmd == MFB_CMD_SYS_GET_INFO)
    {
        handle_sys_get_info(seq);
        return;
    }
    if (cmd == MFB_CMD_MODE_SET)
    {
        handle_mode_set(seq, payload, len);
        return;
    }
    if (cmd == MFB_CMD_UART_TX)
    {
        handle_uart_tx(seq, payload, len);
        return;
    }

    /* ---- SPI commands require SPI mode ---- */
    if ((cmd == MFB_CMD_SPI_GET_STATE) || (cmd == MFB_CMD_SPI_SET_ROLE) ||
        (cmd == MFB_CMD_SPI_SET_CONFIG) || (cmd == MFB_CMD_SPI_MASTER_XFER) ||
        (cmd == MFB_CMD_SPI_SLAVE_SET_TX) ||
        (cmd == MFB_CMD_SPI_SLAVE_CLEAR_RX) || (cmd == MFB_CMD_SPI_GET_RX) ||
        (cmd == MFB_CMD_SPI_SLAVE_SET_MODE) ||
        (cmd == MFB_CMD_SPI_SLAVE_SET_MEM) ||
        (cmd == MFB_CMD_SPI_SLAVE_GET_MEM))
    {
        if (g_mode != MFB_MODE_SPI)
        {
            send_status(cmd, seq, MFB_STATUS_STATE_NOT_ALLOWED);
            return;
        }
    }

    /* ---- I2C commands require I2C mode ---- */
    if ((cmd == MFB_CMD_I2C_GET_STATE) || (cmd == MFB_CMD_I2C_SET_ROLE) ||
        (cmd == MFB_CMD_I2C_SET_CONFIG) || (cmd == MFB_CMD_I2C_SCAN) ||
        (cmd == MFB_CMD_I2C_MASTER_WRITE) || (cmd == MFB_CMD_I2C_MASTER_READ) ||
        (cmd == MFB_CMD_I2C_MASTER_WR_READ) ||
        (cmd == MFB_CMD_I2C_SLAVE_SET_TX) ||
        (cmd == MFB_CMD_I2C_SLAVE_CLEAR_RX) || (cmd == MFB_CMD_I2C_GET_RX) ||
        (cmd == MFB_CMD_I2C_SLAVE_SET_MEM) ||
        (cmd == MFB_CMD_I2C_SLAVE_GET_MEM))
    {
        if (g_mode != MFB_MODE_I2C)
        {
            send_status(cmd, seq, MFB_STATUS_STATE_NOT_ALLOWED);
            return;
        }
    }

    switch (cmd)
    {
        case MFB_CMD_I2C_GET_STATE:
            handle_i2c_get_state(seq);
            break;
        case MFB_CMD_I2C_SET_ROLE:
            handle_i2c_set_role(seq, payload, len);
            break;
        case MFB_CMD_I2C_SET_CONFIG:
            handle_i2c_set_config(seq, payload, len);
            break;
        case MFB_CMD_I2C_SCAN:
            handle_i2c_scan(seq, payload, len);
            break;
        case MFB_CMD_I2C_MASTER_WRITE:
            handle_i2c_master_write(seq, payload, len);
            break;
        case MFB_CMD_I2C_MASTER_READ:
            handle_i2c_master_read(seq, payload, len);
            break;
        case MFB_CMD_I2C_MASTER_WR_READ:
            handle_i2c_master_wr_read(seq, payload, len);
            break;
        case MFB_CMD_I2C_SLAVE_SET_TX:
            handle_i2c_slave_set_tx(seq, payload, len);
            break;
        case MFB_CMD_I2C_SLAVE_CLEAR_RX:
            handle_i2c_slave_clear_rx(seq);
            break;
        case MFB_CMD_I2C_GET_RX:
            handle_i2c_get_rx(seq);
            break;
        case MFB_CMD_I2C_SLAVE_SET_MEM:
            handle_i2c_slave_set_mem(seq, payload, len);
            break;
        case MFB_CMD_I2C_SLAVE_GET_MEM:
            handle_i2c_slave_get_mem(seq);
            break;
        case MFB_CMD_SPI_GET_STATE:
            handle_spi_get_state(seq);
            break;
        case MFB_CMD_SPI_SET_ROLE:
            handle_spi_set_role(seq, payload, len);
            break;
        case MFB_CMD_SPI_SET_CONFIG:
            handle_spi_set_config(seq, payload, len);
            break;
        case MFB_CMD_SPI_MASTER_XFER:
            handle_spi_master_xfer(seq, payload, len);
            break;
        case MFB_CMD_SPI_SLAVE_SET_TX:
            handle_spi_slave_set_tx(seq, payload, len);
            break;
        case MFB_CMD_SPI_SLAVE_CLEAR_RX:
            handle_spi_slave_clear_rx(seq);
            break;
        case MFB_CMD_SPI_GET_RX:
            handle_spi_get_rx(seq);
            break;
        case MFB_CMD_SPI_SLAVE_SET_MODE:
            handle_spi_slave_set_mode(seq, payload, len);
            break;
        case MFB_CMD_SPI_SLAVE_SET_MEM:
            handle_spi_slave_set_mem(seq, payload, len);
            break;
        case MFB_CMD_SPI_SLAVE_GET_MEM:
            handle_spi_slave_get_mem(seq);
            break;
        default:
            send_status(cmd, seq, MFB_STATUS_NOT_SUPPORTED);
            break;
    }
}

/*==============================================================================
 *  Mode tasks
 *============================================================================*/
static void uart_task(void)
{
    uint8_t  buf[MFB_UART_DATA_MAX];
    uint16_t count;

    for (;;)
    {
        if (bsp_uart_available() == 0U)
        {
            break;
        }
        if (CDC_TxFree() < (uint16_t)(MFB_PROTO_MAX_FRAME + 1U))
        {
            break;
        }
        count = 0U;
        while ((count < MFB_UART_DATA_MAX) && (bsp_uart_available() > 0U))
        {
            buf[count] = bsp_uart_read();
            count++;
        }
        if (count > 0U)
        {
            mfb_proto_send_frame(MFB_CMD_UART_RX, 0U, buf, (uint8_t)count);
        }
        if (count < MFB_UART_DATA_MAX)
        {
            break;
        }
    }
}

static void i2c_task(void)
{
    uint8_t  events;
    uint16_t count;
    const uint8_t *tx_data;

    if (g_i2c_role != MFB_I2C_ROLE_SLAVE)
    {
        return;
    }

    events = bsp_i2c_slave_get_event();

    if ((events & BSP_I2C_EVT_ADDR_WRITE) != 0U)
    {
        i2c_send_event(MFB_I2C_EVT_ADDR_WRITE, NULL, 0U);
    }
    if ((events & BSP_I2C_EVT_RX_DONE) != 0U)
    {
        count = bsp_i2c_slave_get_rx_count();
        if (count > MFB_I2C_DATA_MAX)
        {
            count = MFB_I2C_DATA_MAX;
        }
        g_slave_rx_len = count;
        i2c_send_event(MFB_I2C_EVT_RX_DONE, g_slave_rx_buf, (uint8_t)count);
    }
    if ((events & BSP_I2C_EVT_ADDR_READ) != 0U)
    {
        i2c_send_event(MFB_I2C_EVT_ADDR_READ, NULL, 0U);
    }
    if ((events & BSP_I2C_EVT_TX_DONE) != 0U)
    {
        count = bsp_i2c_slave_get_tx_count();
        if (count > MFB_I2C_DATA_MAX)
        {
            count = MFB_I2C_DATA_MAX;
        }
        tx_data = bsp_i2c_slave_get_tx_data();
        i2c_send_event(MFB_I2C_EVT_TX_DONE, tx_data, (uint8_t)count);
    }
    if ((events & BSP_I2C_EVT_ERROR) != 0U)
    {
        g_i2c_last_error = MFB_STATUS_BUS_ERROR;
        i2c_send_event(MFB_I2C_EVT_ERROR, NULL, 0U);
        bsp_i2c_recover();
    }

    if ((hi2c1.State == HAL_I2C_STATE_BUSY_TX_LISTEN) ||
        (hi2c1.State == HAL_I2C_STATE_BUSY_RX_LISTEN))
    {
        if (g_i2c_busy_seen == 0U)
        {
            g_i2c_busy_seen = 1U;
            g_i2c_busy_since = bsp_get_tick();
        }
        else if ((uint32_t)(bsp_get_tick() - g_i2c_busy_since) >=
                 MFB_I2C_BUSY_TIMEOUT_MS)
        {
            bsp_i2c_recover();
            g_i2c_busy_seen = 0U;
        }
    }
    else
    {
        g_i2c_busy_seen = 0U;
    }

    if (hi2c1.State == HAL_I2C_STATE_READY)
    {
        i2c_arm_slave();
    }
}

static void spi_task(void)
{
    uint8_t  events;
    uint16_t count;
    const uint8_t *data;

    if (g_spi_role != MFB_SPI_ROLE_SLAVE)
    {
        return;
    }

    events = bsp_spi_slave_get_event();

    if ((events & BSP_SPI_EVT_RX_DONE) != 0U)
    {
        count = bsp_spi_slave_get_rx_count();
        if (count > MFB_SPI_DATA_MAX)
        {
            count = MFB_SPI_DATA_MAX;
        }
        g_spi_slave_rx_len = count;
        if (count > 0U)
        {
            data = bsp_spi_slave_get_rx_data();
            memcpy(g_spi_slave_rx_buf, data, count);
        }
        spi_send_event(MFB_SPI_EVT_RX_DONE, g_spi_slave_rx_buf,
                       (uint8_t)count);
    }
    if ((events & BSP_SPI_EVT_TX_DONE) != 0U)
    {
        count = bsp_spi_slave_get_tx_count();
        if (count > MFB_SPI_DATA_MAX)
        {
            count = MFB_SPI_DATA_MAX;
        }
        data = bsp_spi_slave_get_tx_data();
        spi_send_event(MFB_SPI_EVT_TX_DONE, data, (uint8_t)count);
    }
    if ((events & BSP_SPI_EVT_ERROR) != 0U)
    {
        g_spi_last_error = MFB_STATUS_BUS_ERROR;
        spi_send_event(MFB_SPI_EVT_ERROR, NULL, 0U);
    }
}

/*==============================================================================
 *  Public API
 *============================================================================*/
void app_mfb_init(void)
{
    mfb_proto_parser_init(&g_parser);

    g_mode = MFB_MODE_UART;
    g_i2c_role = MFB_I2C_ROLE_MASTER;
    g_i2c_speed_code = MFB_I2C_SPEED_400K;
    g_i2c_own_addr7 = BSP_I2C_SLAVE_ADDR7;
    g_i2c_last_error = MFB_STATUS_OK;
    g_i2c_busy_seen = 0U;
    g_i2c_busy_since = 0U;

    g_spi_role = MFB_SPI_ROLE_MASTER;
    g_spi_mode = 0U;
    g_spi_presc = 4U;
    g_spi_firstbit = 0U;
    g_spi_slave_mode = MFB_SPI_SLAVE_MODE_REG;
    g_spi_last_error = MFB_STATUS_OK;
    g_spi_slave_rx_len = 0U;
    memset(g_spi_slave_rx_buf, 0, sizeof(g_spi_slave_rx_buf));
    memset(g_spi_slave_tx_buf, 0xFF, sizeof(g_spi_slave_tx_buf));
    g_spi_slave_tx_len = 1U;

    memset(g_slave_rx_buf, 0, sizeof(g_slave_rx_buf));
    g_slave_rx_len = 0U;
    memset(g_slave_tx_buf, 0, sizeof(g_slave_tx_buf));
    g_slave_tx_buf[0] = 0xFFU;
    g_slave_tx_len = 1U;
    i2c_pad_slave_tx(1U);

    g_line_coding.bitrate = 115200U;
    g_line_coding.format = 0U;
    g_line_coding.paritytype = 0U;
    g_line_coding.datatype = 8U;
    g_line_coding_valid = 0U;
}

void app_mfb_task(void)
{
    uint8_t  buf[64];
    uint16_t n;
    uint16_t i;
    USBD_CDC_LineCodingTypeDef line;

    if (CDC_TakeLineCodingChange(&line) != 0U)
    {
        g_line_coding = line;
        g_line_coding_valid = 1U;
        if (g_mode == MFB_MODE_UART)
        {
            bsp_uart_set_line_coding(line.bitrate, line.format,
                                     line.paritytype, line.datatype);
        }
    }

    for (;;)
    {
        n = CDC_Read(buf, sizeof(buf));
        if (n == 0U)
        {
            break;
        }
        for (i = 0U; i < n; i++)
        {
            if (mfb_proto_parse_byte(&g_parser, buf[i]) != 0U)
            {
                dispatch_command();
            }
        }
    }
    CDC_RxResume();

    if (g_mode == MFB_MODE_UART)
    {
        uart_task();
    }
    else if (g_mode == MFB_MODE_I2C)
    {
        i2c_task();
    }
    else if (g_mode == MFB_MODE_SPI)
    {
        spi_task();
    }

    CDC_Flush();
}

/* end of file */
