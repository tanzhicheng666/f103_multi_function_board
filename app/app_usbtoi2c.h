/**
 ******************************************************************************
 * @file    app_usbtoi2c.h
 * @brief   USB CDC <-> I2C1 bidirectional bridge (two boards).
 *
 *          One board is built as I2C master, the other as I2C slave
 *          (BSP_I2C_ROLE in bsp_i2c.h). Both sides exchange fixed 64-byte
 *          frames carrying up to 61 bytes of serial data plus CRC16.
 *
 *          I2C is half-duplex: the master writes its frame to the slave and
 *          then reads the slave's frame. The slave answers each transfer in
 *          HAL listen mode.
 *
 * @author  Tim
 * @date    2026-12-15
 ******************************************************************************
 */
#ifndef __APP_USBTOI2C_H
#define __APP_USBTOI2C_H

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Init. Call after bsp_usb_init() and bsp_i2c_init(). ---- */
void app_usbtoi2c_init(void);

/* ---- Main-loop task. Never blocks for long. ---- */
void app_usbtoi2c_task(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_USBTOI2C_H */

/* end of file */
