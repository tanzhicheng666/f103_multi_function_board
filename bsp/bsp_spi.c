/**
 ******************************************************************************
 * @file    bsp_spi.c
 * @brief   SPI2 driver, master or slave selected by BSP_SPI_ROLE.
 *
 *          Master: PB12 is a GPIO chip select (idle high, low around each
 *          transfer). STM32F1 hardware NSS output does not actively drive
 *          high when SPE=0, so software CS is used.
 *
 *          Slave: PB12 is hardware NSS input. The transfer uses interrupt
 *          mode; the app arms one full-duplex buffer and waits for the done
 *          flag.
 *
 *          Mode 0, MSB first, 8-bit. SPI2 is on APB1 (36 MHz); master
 *          prescaler 32 -> 1.125 MHz.
 *
 * @author  Tim
 * @date    2026-12-15
 ******************************************************************************
 */
#include "bsp_spi.h"

SPI_HandleTypeDef hspi2;

#if BSP_SPI_ROLE == BSP_SPI_ROLE_SLAVE
static volatile uint8_t g_slave_done;
#endif

/*==============================================================================
 *  Function: void bsp_spi_init(void)
 *  brief:    Configure SPI2 for the selected role.
 *============================================================================*/
void bsp_spi_init(void)
{
    hspi2.Instance               = SPI2;
#if BSP_SPI_ROLE == BSP_SPI_ROLE_SLAVE
    hspi2.Init.Mode              = SPI_MODE_SLAVE;
    hspi2.Init.NSS               = SPI_NSS_HARD_INPUT;
#else
    hspi2.Init.Mode              = SPI_MODE_MASTER;
    hspi2.Init.NSS               = SPI_NSS_SOFT;
#endif
    hspi2.Init.Direction         = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize          = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity       = SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase          = SPI_PHASE_1EDGE;
    hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
    hspi2.Init.FirstBit          = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode            = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation    = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial     = 10U;

    if (HAL_SPI_Init(&hspi2) != HAL_OK)
    {
        while (1) { }
    }
}

/*==============================================================================
 *  Function: int bsp_spi_transfer(const uint8_t *tx, uint8_t *rx,
 *                                 uint16_t len, uint32_t timeout_ms)
 *  brief:    Master full-duplex transfer. PB12 CS low for the whole buffer.
 *  Return:   0 = OK, -1 = error/not master.
 *============================================================================*/
int bsp_spi_transfer(const uint8_t *tx, uint8_t *rx, uint16_t len,
                     uint32_t timeout_ms)
{
#if BSP_SPI_ROLE == BSP_SPI_ROLE_MASTER
    HAL_StatusTypeDef status;

    if ((tx == NULL) || (rx == NULL) || (len == 0U))
    {
        return -1;
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(&hspi2, (uint8_t *)tx, rx, len,
                                     timeout_ms);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

    return (status == HAL_OK) ? 0 : -1;
#else
    (void)tx; (void)rx; (void)len; (void)timeout_ms;
    return -1;
#endif
}

/*==============================================================================
 *  Function: int bsp_spi_transmit(const uint8_t *data, uint16_t len,
 *                                 uint32_t timeout_ms)
 *  brief:    Master one-way transmit, MISO ignored.
 *  Return:   0 = OK, -1 = error/not master.
 *============================================================================*/
int bsp_spi_transmit(const uint8_t *data, uint16_t len, uint32_t timeout_ms)
{
#if BSP_SPI_ROLE == BSP_SPI_ROLE_MASTER
    HAL_StatusTypeDef status;

    if ((data == NULL) || (len == 0U))
    {
        return 0;
    }

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET);
    status = HAL_SPI_Transmit(&hspi2, (uint8_t *)data, len, timeout_ms);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

    return (status == HAL_OK) ? 0 : -1;
#else
    (void)data; (void)len; (void)timeout_ms;
    return -1;
#endif
}

/*==============================================================================
 *  Function: int bsp_spi_slave_arm(const uint8_t *tx, uint8_t *rx,
 *                                  uint16_t len)
 *  brief:    Slave interrupt transfer. Buffers must stay valid until done.
 *  Return:   0 = armed, -1 = busy/error/not slave.
 *============================================================================*/
int bsp_spi_slave_arm(const uint8_t *tx, uint8_t *rx, uint16_t len)
{
#if BSP_SPI_ROLE == BSP_SPI_ROLE_SLAVE
    HAL_StatusTypeDef status;

    if ((tx == NULL) || (rx == NULL) || (len == 0U))
    {
        return -1;
    }
    if (hspi2.State != HAL_SPI_STATE_READY)
    {
        return -1;
    }

    g_slave_done = 0U;
    status = HAL_SPI_TransmitReceive_IT(&hspi2, (uint8_t *)tx, rx, len);
    return (status == HAL_OK) ? 0 : -1;
#else
    (void)tx; (void)rx; (void)len;
    return -1;
#endif
}

/*==============================================================================
 *  Function: uint8_t bsp_spi_slave_done(void)
 *  brief:    1 when the slave transfer completed (or errored).
 *============================================================================*/
uint8_t bsp_spi_slave_done(void)
{
#if BSP_SPI_ROLE == BSP_SPI_ROLE_SLAVE
    uint8_t done = g_slave_done;
    g_slave_done = 0U;
    return done;
#else
    return 0U;
#endif
}

/*==============================================================================
 *  HAL SPI MSP: role-dependent pins / IRQ.
 *============================================================================*/
void HAL_SPI_MspInit(SPI_HandleTypeDef *hspi)
{
    GPIO_InitTypeDef gpio = {0};

    if (hspi->Instance == SPI2)
    {
        __HAL_RCC_SPI2_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

#if BSP_SPI_ROLE == BSP_SPI_ROLE_SLAVE
        /* NSS, SCK and MOSI are inputs driven by the master. */
        gpio.Pin  = GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_15;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOB, &gpio);

        /* MISO is driven by the slave. */
        gpio.Pin   = GPIO_PIN_14;
        gpio.Mode  = GPIO_MODE_AF_PP;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOB, &gpio);

        HAL_NVIC_SetPriority(SPI2_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(SPI2_IRQn);
#else
        /* PB12 is a software chip select: push-pull output, idle high. */
        gpio.Pin   = GPIO_PIN_12;
        gpio.Mode  = GPIO_MODE_OUTPUT_PP;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOB, &gpio);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

        /* SCK and MOSI are alternate-function push-pull outputs. */
        gpio.Pin   = GPIO_PIN_13 | GPIO_PIN_15;
        gpio.Mode  = GPIO_MODE_AF_PP;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOB, &gpio);

        /* MISO is an input on the master. */
        gpio.Pin  = GPIO_PIN_14;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOB, &gpio);
#endif
    }
}

void HAL_SPI_MspDeInit(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2)
    {
#if BSP_SPI_ROLE == BSP_SPI_ROLE_SLAVE
        HAL_NVIC_DisableIRQ(SPI2_IRQn);
#endif
        __HAL_RCC_SPI2_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIOB, GPIO_PIN_12 | GPIO_PIN_13 |
                              GPIO_PIN_14 | GPIO_PIN_15);
    }
}

/*==============================================================================
 *  SPI slave callbacks: completion and error both wake the app to re-arm.
 *============================================================================*/
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
#if BSP_SPI_ROLE == BSP_SPI_ROLE_SLAVE
    if (hspi->Instance == SPI2)
    {
        g_slave_done = 1U;
    }
#else
    (void)hspi;
#endif
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
#if BSP_SPI_ROLE == BSP_SPI_ROLE_SLAVE
    if (hspi->Instance == SPI2)
    {
        g_slave_done = 1U;
    }
#else
    (void)hspi;
#endif
}

/* end of file */
