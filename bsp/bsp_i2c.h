/**
 ******************************************************************************
 * @file    bsp_i2c.h
 * @brief   I2C1 driver with runtime master / slave role selection.
 *
 *          Pins: PB6=SCL, PB7=SDA (AF open-drain, external pull-ups).
 *          Speed: 100 kHz or 400 kHz, 7-bit addressing.
 *
 *          The role is selected at runtime by bsp_i2c_configure(), which
 *          de-initialises and re-initialises I2C1. Both master and slave code
 *          paths are always compiled so a role switch needs no reflash.
 *
 *          Master: blocking write/read to a 7-bit slave address.
 *          Slave : listen-mode interrupt driver; the app supplies one fixed
 *          RX buffer and one fixed TX buffer for every transfer.
 *
 * @author  Tim
 * @date    2026-12-18
 ******************************************************************************
 */
#ifndef __BSP_I2C_H
#define __BSP_I2C_H

#include "stm32f1xx_hal.h"

/* ---- Runtime role values ---- */
#define BSP_I2C_ROLE_MASTER   0U
#define BSP_I2C_ROLE_SLAVE    1U

/* ---- Compile-time defaults (kept for reference / legacy callers) ---- */
#define BSP_I2C_SLAVE_ADDR7   0x30U
#define BSP_I2C_SLAVE_ADDR8   (BSP_I2C_SLAVE_ADDR7 << 1)
#define BSP_I2C_SPEED_HZ      400000U

/* ---- Error codes returned by bsp_i2c_get_last_error() ---- */
#define BSP_I2C_ERR_NONE      0U
#define BSP_I2C_ERR_NACK      1U
#define BSP_I2C_ERR_TIMEOUT   3U
#define BSP_I2C_ERR_BUS       4U
#define BSP_I2C_ERR_PARAM     5U
#define BSP_I2C_ERR_STATE     6U

/* ---- Slave event flags (returned by bsp_i2c_slave_get_event) ---- */
#define BSP_I2C_EVT_RX_DONE    0x01U
#define BSP_I2C_EVT_TX_DONE    0x02U
#define BSP_I2C_EVT_LISTEN     0x04U
#define BSP_I2C_EVT_ERROR      0x08U
#define BSP_I2C_EVT_ADDR_WRITE 0x10U
#define BSP_I2C_EVT_ADDR_READ  0x20U

extern I2C_HandleTypeDef hi2c1;

/* ---- Runtime configuration: de-init, apply role/speed/address, init. ---- */
int      bsp_i2c_configure(uint8_t role, uint32_t speed_hz, uint8_t own_addr7);

/* ---- Legacy init: compile-time defaults above. ---- */
void     bsp_i2c_init(void);

/* ---- Release I2C1 and its GPIO (used when leaving I2C mode). ---- */
void     bsp_i2c_deinit(void);

/* ---- Runtime state queries ---- */
uint8_t  bsp_i2c_get_role(void);
uint32_t bsp_i2c_get_speed(void);
uint8_t  bsp_i2c_get_own_addr(void);
uint8_t  bsp_i2c_get_last_error(void);
uint8_t  bsp_i2c_is_ready(void);

/* ---- Master: write/read len bytes to/from a 7-bit address.
        Returns 0 on success, -1 otherwise (see bsp_i2c_get_last_error). ---- */
int      bsp_i2c_master_write(uint8_t addr7, const uint8_t *data, uint16_t len,
                              uint32_t timeout_ms);
int      bsp_i2c_master_read(uint8_t addr7, uint8_t *data, uint16_t len,
                             uint32_t timeout_ms);

/* ---- Master: combined write-then-read. write_data is a 1 or 2 byte register
        address (16-bit address is big-endian); sent with a repeated start. ---- */
int      bsp_i2c_master_write_read(uint8_t addr7,
                                   const uint8_t *write_data,
                                   uint16_t write_len,
                                   uint8_t *read_data, uint16_t read_len,
                                   uint32_t timeout_ms);

/* ---- Slave: register buffers and enter listen mode. tx_buf is copied into
        an internal padded 128-byte buffer; tx_len must be 1..64. A plain read
        returns from offset 0; a combined write+read uses the written 1 or 2
        big-endian bytes as the register offset into the reply buffer. Every
        read offers a full 64-byte window (out-of-range bytes are 0xFF). ---- */
int      bsp_i2c_slave_start(uint8_t *rx_buf, uint16_t rx_len,
                             const uint8_t *tx_buf, uint16_t tx_len);

/* ---- Slave: replace TX buffer / length without leaving listen mode. ---- */
int      bsp_i2c_slave_update_tx(const uint8_t *tx_buf, uint16_t tx_len);

/* ---- Slave: take and clear pending event flags. ---- */
uint8_t  bsp_i2c_slave_get_event(void);

/* ---- Slave: byte counts and TX pointer of the last completed RX / TX transfer. ---- */
uint16_t bsp_i2c_slave_get_rx_count(void);
uint16_t bsp_i2c_slave_get_tx_count(void);
const uint8_t *bsp_i2c_slave_get_tx_data(void);

/* ---- Recover from a bus error / stuck SCL by re-initialising I2C1. ---- */
void     bsp_i2c_recover(void);

#endif /* __BSP_I2C_H */

/* end of file */
