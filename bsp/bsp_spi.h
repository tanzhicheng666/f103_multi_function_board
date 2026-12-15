/**
 ******************************************************************************
 * @file    bsp_spi.h
 * @brief   SPI2 driver, selectable as master or slave at compile time.
 *
 *          Pins: PB13=SCK, PB14=MISO, PB15=MOSI, PB12=NSS/CS.
 *          Mode 0, MSB first, 8-bit.
 *
 *          Master: PB12 is a software chip select (GPIO output, idle high).
 *          Slave : PB12 is hardware NSS input; the master drives it low.
 *
 *          Build one board as master and the other as slave by changing
 *          BSP_SPI_ROLE on one of them.
 *
 * @author  Tim
 * @date    2026-12-15
 ******************************************************************************
 */
#ifndef __BSP_SPI_H
#define __BSP_SPI_H

#include "stm32f1xx_hal.h"

/* ---- Role selection: build one board master, the other slave ---- */
#define BSP_SPI_ROLE_MASTER   0U
#define BSP_SPI_ROLE_SLAVE    1U
#define BSP_SPI_ROLE          BSP_SPI_ROLE_SLAVE

/* Handle -- exposed for the SPI interrupt handler. */
extern SPI_HandleTypeDef hspi2;

/* ---- Init SPI2 and its GPIO. Role-dependent. ---- */
void bsp_spi_init(void);

/* ---- Master: full-duplex transfer. PB12 CS is low for the whole buffer.
        Returns 0 on success, -1 otherwise. Blocking. Slave build: -1. ---- */
int bsp_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t len,
                     uint32_t timeout_ms);

/* ---- Master: one-way transmit (MISO ignored). Slave build: -1. ---- */
int bsp_spi_transmit(const uint8_t *data, uint16_t len, uint32_t timeout_ms);

/* ---- Slave: arm one interrupt-driven full-duplex transfer.
        tx/rx buffers must stay valid until bsp_spi_slave_done() is 1.
        Master build: -1. ---- */
int bsp_spi_slave_arm(const uint8_t *tx, uint8_t *rx, uint16_t len);

/* ---- Slave: 1 when the armed transfer completed (or errored). ---- */
uint8_t bsp_spi_slave_done(void);

#endif /* __BSP_SPI_H */

/* end of file */
