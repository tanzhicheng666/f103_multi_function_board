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

/* ---- Slave register file: 64 bytes, 8-bit register pointer ---- */
#define BSP_I2C_SLAVE_MEM_SIZE  64U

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

/* ---- Master: combined write-then-read (repeated start). The write phase is
        1 or 2 bytes opaque to the master; an MFB slave treats byte 0 as the
        8-bit register pointer and any byte 1 as data written at that pointer. ---- */
int      bsp_i2c_master_write_read(uint8_t addr7,
                                   const uint8_t *write_data,
                                   uint16_t write_len,
                                   uint8_t *read_data, uint16_t read_len,
                                   uint32_t timeout_ms);

/* ---- Slave: register buffers and enter listen mode. The slave owns a
        64-byte register file (initially 0xFF) and an 8-bit register pointer:
          - master write of 1 byte  : sets the pointer (0..255)
          - master write of >=2 bytes: first byte is the pointer, remaining
            bytes are written to the register file from that pointer with
            auto-increment (only registers 0..63 exist; pointer >= 64
            ignores writes)
          - master read: returns registers from the current pointer with
            auto-increment; registers >= 64 read as 0xFF
          - pointer is reset to 0 on STOP ---- */
int      bsp_i2c_slave_start(uint8_t *rx_buf, uint16_t rx_len);

/* ---- Slave: write 1..(64-offset) bytes into the register file. ---- */
int      bsp_i2c_slave_set_mem(uint16_t offset, const uint8_t *data,
                               uint16_t len);

/* ---- Slave: copy the 64-byte register file to dst. ---- */
void     bsp_i2c_slave_copy_mem(uint8_t *dst);

/* ---- Slave: legacy helper, writes bytes from offset 0 and pads the rest
        of the register file with 0xFF. ---- */
int      bsp_i2c_slave_update_tx(const uint8_t *tx_buf, uint16_t tx_len);

/* ---- Slave: take and clear pending event flags. ---- */
uint8_t  bsp_i2c_slave_get_event(void);

/* ---- Slave: byte counts and TX pointer of the last completed RX / TX transfer. ---- */
uint16_t bsp_i2c_slave_get_rx_count(void);
uint16_t bsp_i2c_slave_get_tx_count(void);
const uint8_t *bsp_i2c_slave_get_tx_data(void);

/* ---- Recover from a bus error / stuck SCL by re-initialising I2C1. ---- */
void     bsp_i2c_recover(void);

/* ---- Master: clear a stale BUSY flag (both lines released) or a non-READY
        state before a transfer. A peer's pin re-init can glitch the bus and
        leave BUSY latched; HAL would otherwise time out before START. ---- */
void     bsp_i2c_master_prepare(void);

#endif /* __BSP_I2C_H */

/* end of file */
