/**
 ******************************************************************************
 * @file    bsp_spi.h
 * @brief   SPI2 driver with runtime master / slave role and format selection.
 *
 *          Pins: PB13=SCK, PB14=MISO, PB15=MOSI, PB12=NSS/CS.
 *          8-bit data, mode 0..3 (CPOL/CPHA), MSB or LSB first.
 *
 *          Master: PB12 is a software chip select (GPIO output, idle high).
 *          Slave : PB12 is hardware NSS input and also an EXTI source; a
 *                  frame is delimited by CS low -> high, like a real SPI
 *                  slave device. Bytes are received / sent one at a time in
 *                  the SPI2 interrupt, so the master may clock any length
 *                  from 1 to 64 bytes per frame.
 *
 *          The role is selected at runtime by bsp_spi_configure(); both
 *          master and slave code paths are always compiled.
 *
 * @author  Tim
 * @date    2026-12-19
 ******************************************************************************
 */
#ifndef __BSP_SPI_H
#define __BSP_SPI_H

#include "stm32f1xx_hal.h"

/* ---- Runtime role values ---- */
#define BSP_SPI_ROLE_MASTER     0U
#define BSP_SPI_ROLE_SLAVE      1U

/* ---- SPI mode values (CPOL << 1 | CPHA) ---- */
#define BSP_SPI_MODE_0          0U
#define BSP_SPI_MODE_3          3U

/* ---- Prescaler codes: 0=/2 .. 7=/256 (APB1 36 MHz) ---- */
#define BSP_SPI_PRESC_DIV2      0U
#define BSP_SPI_PRESC_DIV256    7U
#define BSP_SPI_PRESC_COUNT     8U

/* ---- Bit order values ---- */
#define BSP_SPI_FIRSTBIT_MSB    0U
#define BSP_SPI_FIRSTBIT_LSB    1U

/* ---- Data limits ---- */
#define BSP_SPI_DATA_MAX        64U
#define BSP_SPI_SLAVE_MEM_SIZE  64U

/* ---- Slave reply modes ---- */
#define BSP_SPI_SLAVE_MODE_RAW  0U   /* CS frame returns reply buffer from byte 0 */
#define BSP_SPI_SLAVE_MODE_REG  1U   /* register file with command opcodes     */

/* ---- Register-mode opcodes (SPI-native, Flash-like) ---- */
#define BSP_SPI_OP_WRITE_REGS   0x02U  /* [02][addr][data...]                   */
#define BSP_SPI_OP_READ_REGS    0x03U  /* [03][addr][dummy][data...]            */

/* ---- Error codes (same values as MFB protocol status) ---- */
#define BSP_SPI_ERR_NONE        0U
#define BSP_SPI_ERR_TIMEOUT     3U
#define BSP_SPI_ERR_BUS         4U
#define BSP_SPI_ERR_PARAM       5U
#define BSP_SPI_ERR_STATE       6U

/* ---- Slave event flags (returned by bsp_spi_slave_get_event) ---- */
#define BSP_SPI_EVT_RX_DONE     0x01U
#define BSP_SPI_EVT_TX_DONE     0x02U
#define BSP_SPI_EVT_ERROR       0x04U

extern SPI_HandleTypeDef hspi2;

/* ---- Runtime configuration: de-init, apply role/mode/prescaler/bit order,
        init. Returns 0 on success, -1 on failure. ---- */
int      bsp_spi_configure(uint8_t role, uint8_t mode, uint8_t presc_code,
                           uint8_t firstbit);

/* ---- Release SPI2, its GPIO, SPI2 IRQ and EXTI. ---- */
void     bsp_spi_deinit(void);

/* ---- Runtime state queries ---- */
uint8_t  bsp_spi_get_role(void);
uint8_t  bsp_spi_get_mode(void);
uint8_t  bsp_spi_get_presc(void);
uint8_t  bsp_spi_get_firstbit(void);
uint8_t  bsp_spi_get_last_error(void);
uint8_t  bsp_spi_is_ready(void);
uint8_t  bsp_spi_slave_is_armed(void);

/* ---- Master: full-duplex transfer; PB12 CS is low for the whole buffer.
        tx/rx must each hold len (1..64) bytes. Blocking with timeout.
        Returns 0 on success, -1 otherwise (see bsp_spi_get_last_error). ---- */
int      bsp_spi_master_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len,
                             uint32_t timeout_ms);

/* ---- Slave: copy the reply buffer (1..64 bytes, padded with 0xFF) and
        start receiving frames. CS rising edge completes one frame. ---- */
int      bsp_spi_slave_start(const uint8_t *tx, uint16_t tx_len);

/* ---- Slave: replace the reply buffer without disturbing the current
        frame. len must be 1..64. ---- */
int      bsp_spi_slave_update_tx(const uint8_t *tx, uint16_t tx_len);

/* ---- Slave: select reply mode (RAW / REG). REG mode uses SPI command
        opcodes (same idea as W25Q Flash):
          byte 0 = opcode: 0x02 = write registers, 0x03 = read registers
          byte 1 = register address (0..63)
          write: bytes 2.. are stored into the register file, auto-increment
          read : byte 2 is a dummy byte (slave sends 0xFF), bytes 3.. return
                 register data, auto-increment; address >= 64 returns 0xFF
        ---- */
int      bsp_spi_slave_set_mode(uint8_t mode);
uint8_t  bsp_spi_slave_get_mode(void);

/* ---- Slave: write 1..(64-offset) bytes into the register file. ---- */
int      bsp_spi_slave_set_mem(uint16_t offset, const uint8_t *data,
                               uint16_t len);

/* ---- Slave: copy the 64-byte register file to dst. ---- */
void     bsp_spi_slave_copy_mem(uint8_t *dst);

/* ---- Slave: take and clear pending event flags. ---- */
uint8_t  bsp_spi_slave_get_event(void);

/* ---- Slave: byte count and data of the last completed frame. ---- */
uint16_t bsp_spi_slave_get_rx_count(void);
uint16_t bsp_spi_slave_get_tx_count(void);
const uint8_t *bsp_spi_slave_get_rx_data(void);
const uint8_t *bsp_spi_slave_get_tx_data(void);

/* ---- Interrupt entry points (called from stm32f1xx_it.c). ---- */
void     bsp_spi_irq_handler(void);
void     bsp_spi_exti_handler(void);

#endif /* __BSP_SPI_H */

/* end of file */
