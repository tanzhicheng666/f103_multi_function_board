/**
 ******************************************************************************
 * @file    bsp_i2c.h
 * @brief   I2C1 driver, selectable as master or slave at compile time.
 *
 *          Pins: PB6=SCL, PB7=SDA (AF open-drain, external pull-ups needed).
 *          Speed: BSP_I2C_SPEED_HZ (400 kHz).
 *
 *          Master: blocking write/read to a 7-bit slave address.
 *          Slave : listen-mode interrupt driver; the app supplies one fixed
 *                  RX buffer and one fixed TX buffer for every transfer.
 *
 *          Build one board as master and the other as slave by changing
 *          BSP_I2C_ROLE on one of them.
 *
 * @author  Tim
 * @date    2026-12-15
 ******************************************************************************
 */
#ifndef __BSP_I2C_H
#define __BSP_I2C_H

#include "stm32f1xx_hal.h"

/* ---- Role selection: build one board master, the other slave ---- */
#define BSP_I2C_ROLE_MASTER   0U
#define BSP_I2C_ROLE_SLAVE    1U
#define BSP_I2C_ROLE          BSP_I2C_ROLE_MASTER

/* ---- 7-bit slave address and bus speed ---- */
#define BSP_I2C_SLAVE_ADDR7   0x30U
#define BSP_I2C_SLAVE_ADDR8   (BSP_I2C_SLAVE_ADDR7 << 1)
#define BSP_I2C_SPEED_HZ      400000U

/* ---- Slave event flags (returned by bsp_i2c_slave_get_event) ---- */
#define BSP_I2C_EVT_RX_DONE   0x01U
#define BSP_I2C_EVT_TX_DONE   0x02U
#define BSP_I2C_EVT_LISTEN    0x04U
#define BSP_I2C_EVT_ERROR     0x08U

extern I2C_HandleTypeDef hi2c1;

/* ---- Init I2C1 and its GPIO. ---- */
void bsp_i2c_init(void);

/* ---- Master: write/read len bytes to/from a 7-bit address.
        Returns 0 on success, -1 otherwise. Blocking. ---- */
int bsp_i2c_master_write(uint8_t addr7, const uint8_t *data, uint16_t len,
                         uint32_t timeout_ms);
int bsp_i2c_master_read(uint8_t addr7, uint8_t *data, uint16_t len,
                        uint32_t timeout_ms);

/* ---- Slave: register buffers and enter listen mode.
        Call when hi2c1.State == HAL_I2C_STATE_READY.
        Returns 0 on success, -1 otherwise. ---- */
int bsp_i2c_slave_start(uint8_t *rx_buf, uint16_t rx_len,
                        const uint8_t *tx_buf, uint16_t tx_len);

/* ---- Slave: take and clear pending event flags. ---- */
uint8_t bsp_i2c_slave_get_event(void);

/* ---- Slave: recover from a bus error. The F1 HAL sets CR1.SWRST on BERR
        and leaves it set, which stops the peripheral. Re-init to clear it. ---- */
void bsp_i2c_recover(void);

#endif /* __BSP_I2C_H */

/* end of file */
