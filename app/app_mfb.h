/**
 ******************************************************************************
 * @file    app_mfb.h
 * @brief   MFB Studio command protocol application layer.
 *
 *          Handles framed commands over USB CDC, runtime UART / I2C / SPI
 *          mode selection, and I2C master / slave operations.
 *
 * @author  Tim
 * @date    2026-12-18
 ******************************************************************************
 */
#ifndef __APP_MFB_H
#define __APP_MFB_H

#include <stdint.h>

/* ---- Protocol info ---- */
#define MFB_PROTO_VERSION       1U
#define MFB_FW_VER_MAJOR        0U
#define MFB_FW_VER_MINOR        8U
#define MFB_FW_VER_PATCH        2U

/* ---- Command codes ---- */
#define MFB_CMD_SYS_GET_INFO        0x01U
#define MFB_CMD_MODE_SET            0x02U
#define MFB_CMD_I2C_GET_STATE       0x10U
#define MFB_CMD_I2C_SET_ROLE        0x11U
#define MFB_CMD_I2C_SET_CONFIG      0x12U
#define MFB_CMD_I2C_SCAN            0x20U
#define MFB_CMD_I2C_MASTER_WRITE    0x21U
#define MFB_CMD_I2C_MASTER_READ     0x22U
#define MFB_CMD_I2C_MASTER_WR_READ  0x23U
#define MFB_CMD_I2C_SLAVE_SET_TX    0x30U
#define MFB_CMD_I2C_SLAVE_CLEAR_RX  0x31U
#define MFB_CMD_I2C_EVENT           0x32U
#define MFB_CMD_I2C_GET_RX          0x33U
#define MFB_CMD_I2C_SLAVE_SET_MEM   0x34U
#define MFB_CMD_I2C_SLAVE_GET_MEM   0x35U
#define MFB_CMD_UART_TX             0x40U
#define MFB_CMD_UART_RX             0x41U
#define MFB_CMD_SPI_GET_STATE       0x50U
#define MFB_CMD_SPI_SET_ROLE        0x51U
#define MFB_CMD_SPI_SET_CONFIG      0x52U
#define MFB_CMD_SPI_MASTER_XFER     0x60U
#define MFB_CMD_SPI_SLAVE_SET_TX    0x70U
#define MFB_CMD_SPI_SLAVE_CLEAR_RX  0x71U
#define MFB_CMD_SPI_EVENT           0x72U
#define MFB_CMD_SPI_GET_RX          0x73U
#define MFB_CMD_SPI_SLAVE_SET_MODE  0x74U
#define MFB_CMD_SPI_SLAVE_SET_MEM   0x75U
#define MFB_CMD_SPI_SLAVE_GET_MEM   0x76U

/* ---- Active mode values ---- */
#define MFB_MODE_UART               0U
#define MFB_MODE_I2C                1U
#define MFB_MODE_SPI                2U

/* ---- I2C role values ---- */
#define MFB_I2C_ROLE_MASTER         0U
#define MFB_I2C_ROLE_SLAVE          1U

/* ---- I2C speed codes ---- */
#define MFB_I2C_SPEED_100K          0U
#define MFB_I2C_SPEED_400K          1U

/* ---- SPI role values ---- */
#define MFB_SPI_ROLE_MASTER         0U
#define MFB_SPI_ROLE_SLAVE          1U

/* ---- SPI slave reply modes ---- */
#define MFB_SPI_SLAVE_MODE_RAW      0U
#define MFB_SPI_SLAVE_MODE_REG      1U

/* ---- SPI event codes (CMD_SPI_EVENT payload[0]) ---- */
#define MFB_SPI_EVT_RX_DONE         1U
#define MFB_SPI_EVT_TX_DONE         2U
#define MFB_SPI_EVT_ERROR           3U

/* ---- I2C event codes (CMD_I2C_EVENT payload[0]) ---- */
#define MFB_I2C_EVT_RX_DONE         1U
#define MFB_I2C_EVT_TX_DONE         2U
#define MFB_I2C_EVT_ERROR           3U
#define MFB_I2C_EVT_ADDR_WRITE      4U
#define MFB_I2C_EVT_ADDR_READ       5U

/* ---- Capabilities bitmask ---- */
#define MFB_CAP_UART                0x01U
#define MFB_CAP_I2C                 0x02U
#define MFB_CAP_SPI                 0x04U
#define MFB_CAP_I2C_MASTER          0x08U
#define MFB_CAP_I2C_SLAVE           0x10U
#define MFB_CAP_SPI_MASTER          0x20U
#define MFB_CAP_SPI_SLAVE           0x40U
#define MFB_CAPABILITY_MASK         (MFB_CAP_UART | MFB_CAP_I2C | \
                                     MFB_CAP_SPI | MFB_CAP_I2C_MASTER | \
                                     MFB_CAP_I2C_SLAVE | MFB_CAP_SPI_MASTER | \
                                     MFB_CAP_SPI_SLAVE)

/* ---- Status / error codes (response payload[0]) ---- */
#define MFB_STATUS_OK               0U
#define MFB_STATUS_NACK             1U
#define MFB_STATUS_TIMEOUT          3U
#define MFB_STATUS_BUS_ERROR        4U
#define MFB_STATUS_INVALID_PARAM    5U
#define MFB_STATUS_STATE_NOT_ALLOWED 6U
#define MFB_STATUS_NOT_SUPPORTED    7U

/* ---- Max I2C / UART data bytes per frame ---- */
#define MFB_I2C_DATA_MAX            64U
#define MFB_UART_DATA_MAX           64U
#define MFB_SPI_DATA_MAX            64U
#define MFB_SLAVE_MEM_SIZE          64U

/* ---- Application API ---- */
void    app_mfb_init(void);
void    app_mfb_task(void);

#endif /* __APP_MFB_H */

/* end of file */
