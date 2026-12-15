/**
 ******************************************************************************
 * @file    app_usbtospi.h
 * @brief   USB CDC <-> SPI2 bidirectional bridge (two boards).
 *
 *          One board is built as SPI master, the other as SPI slave
 *          (BSP_SPI_ROLE in bsp_spi.h). Both sides exchange fixed 64-byte
 *          frames carrying up to 61 bytes of serial data plus CRC16. The
 *          master polls every 2 ms, so data flows in both directions even
 *          when one side has nothing to send.
 *
 * @author  Tim
 * @date    2026-12-15
 ******************************************************************************
 */
#ifndef __APP_USBTOSPI_H
#define __APP_USBTOSPI_H

#ifdef __cplusplus
extern "C" {
#endif

/* ---- Init. Call after bsp_usb_init() and bsp_spi_init(). ---- */
void app_usbtospi_init(void);

/* ---- Main-loop task. Never blocks for long. ---- */
void app_usbtospi_task(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_USBTOSPI_H */

/* end of file */
