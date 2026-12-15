/**
 ******************************************************************************
 * @file    bsp_i2c.c
 * @brief   I2C1 driver, master or slave selected by BSP_I2C_ROLE.
 *
 *          PB6=SCL, PB7=SDA, AF open-drain. External 4.7k (or 2.2k at 400 kHz)
 *          pull-ups to 3.3V are required.
 *
 *          Master: blocking HAL_I2C_Master_Transmit/Receive.
 *          Slave : HAL listen mode. HAL_I2C_AddrCallback chooses RX or TX
 *                  depending on the master's direction; one fixed RX buffer
 *                  and one fixed TX buffer are supplied by the app.
 *
 * @author  Tim
 * @date    2026-12-15
 ******************************************************************************
 */
#include "bsp_i2c.h"

I2C_HandleTypeDef hi2c1;

#if BSP_I2C_ROLE == BSP_I2C_ROLE_SLAVE
static uint8_t        *g_slave_rx;
static uint16_t        g_slave_rx_len;
static const uint8_t  *g_slave_tx;
static uint16_t        g_slave_tx_len;
static volatile uint8_t g_slave_events;
#endif

/*==============================================================================
 *  Function: void bsp_i2c_init(void)
 *  brief:    Configure I2C1 as 400 kHz, 7-bit addressing.
 *============================================================================*/
void bsp_i2c_init(void)
{
    hi2c1.Instance             = I2C1;
    hi2c1.Init.ClockSpeed      = BSP_I2C_SPEED_HZ;
    hi2c1.Init.DutyCycle       = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1     = BSP_I2C_SLAVE_ADDR8;
    hi2c1.Init.AddressingMode  = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2     = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode   = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        while (1) { }
    }
}

/*==============================================================================
 *  Master API
 *============================================================================*/
int bsp_i2c_master_write(uint8_t addr7, const uint8_t *data, uint16_t len,
                         uint32_t timeout_ms)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_MASTER
    HAL_StatusTypeDef status;

    if ((data == NULL) || (len == 0U))
    {
        return -1;
    }

    status = HAL_I2C_Master_Transmit(&hi2c1, (uint16_t)(addr7 << 1),
                                     (uint8_t *)data, len, timeout_ms);
    return (status == HAL_OK) ? 0 : -1;
#else
    (void)addr7; (void)data; (void)len; (void)timeout_ms;
    return -1;
#endif
}

int bsp_i2c_master_read(uint8_t addr7, uint8_t *data, uint16_t len,
                        uint32_t timeout_ms)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_MASTER
    HAL_StatusTypeDef status;

    if ((data == NULL) || (len == 0U))
    {
        return -1;
    }

    status = HAL_I2C_Master_Receive(&hi2c1, (uint16_t)(addr7 << 1),
                                    data, len, timeout_ms);
    return (status == HAL_OK) ? 0 : -1;
#else
    (void)addr7; (void)data; (void)len; (void)timeout_ms;
    return -1;
#endif
}

/*==============================================================================
 *  Slave API
 *============================================================================*/
int bsp_i2c_slave_start(uint8_t *rx_buf, uint16_t rx_len,
                        const uint8_t *tx_buf, uint16_t tx_len)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_SLAVE
    if ((rx_buf == NULL) || (tx_buf == NULL) ||
        (rx_len == 0U) || (tx_len == 0U))
    {
        return -1;
    }

    g_slave_rx     = rx_buf;
    g_slave_rx_len = rx_len;
    g_slave_tx     = tx_buf;
    g_slave_tx_len = tx_len;

    /* Do NOT clear g_slave_events here: the I2C ISR may have set RX_DONE just
       after the task's get_event() and before this re-arm; clearing it would
       silently drop a whole received frame. Events are consumed only by the
       atomic bsp_i2c_slave_get_event(). */

    return (HAL_I2C_EnableListen_IT(&hi2c1) == HAL_OK) ? 0 : -1;
#else
    (void)rx_buf; (void)rx_len; (void)tx_buf; (void)tx_len;
    return -1;
#endif
}

uint8_t bsp_i2c_slave_get_event(void)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_SLAVE
    uint8_t  events;
    uint32_t primask;

    /* The event bits are set from the I2C ISR. Read-and-clear must be atomic,
       otherwise an event raised between the read and the clear is lost. */
    primask = __get_PRIMASK();
    __disable_irq();
    events = g_slave_events;
    g_slave_events = 0U;
    __set_PRIMASK(primask);
    return events;
#else
    return 0U;
#endif
}

void bsp_i2c_recover(void)
{
    /* HAL's BERR handler sets CR1.SWRST as a workaround and does not clear
       it. HAL_I2C_Init() toggles SWRST, releases the pins and rebuilds
       CCR/CR2/CR1. Also used by the master after a failed transfer so a
       stuck SCL is released. */
    (void)HAL_I2C_Init(&hi2c1);
}

/*==============================================================================
 *  HAL I2C callbacks
 *============================================================================*/
void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t TransferDirection,
                          uint16_t AddrMatchCode)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_SLAVE
    if ((hi2c->Instance != I2C1) || (g_slave_rx == NULL) ||
        (g_slave_tx == NULL))
    {
        return;
    }
    if (AddrMatchCode != BSP_I2C_SLAVE_ADDR8)
    {
        return;
    }

    if (TransferDirection == I2C_DIRECTION_TRANSMIT)
    {
        /* Master writes: slave receives into g_slave_rx. */
        if (HAL_I2C_Slave_Seq_Receive_IT(hi2c, g_slave_rx, g_slave_rx_len,
                                         I2C_FIRST_AND_LAST_FRAME) != HAL_OK)
        {
            g_slave_events |= BSP_I2C_EVT_ERROR;
        }
    }
    else
    {
        /* Master reads: slave transmits g_slave_tx. */
        if (HAL_I2C_Slave_Seq_Transmit_IT(hi2c, (uint8_t *)g_slave_tx,
                                          g_slave_tx_len,
                                          I2C_FIRST_AND_LAST_FRAME) != HAL_OK)
        {
            g_slave_events |= BSP_I2C_EVT_ERROR;
        }
    }
#else
    (void)hi2c; (void)TransferDirection; (void)AddrMatchCode;
#endif
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_SLAVE
    if (hi2c->Instance == I2C1)
    {
        g_slave_events |= BSP_I2C_EVT_RX_DONE;
    }
#else
    (void)hi2c;
#endif
}

void HAL_I2C_SlaveTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_SLAVE
    if (hi2c->Instance == I2C1)
    {
        g_slave_events |= BSP_I2C_EVT_TX_DONE;
    }
#else
    (void)hi2c;
#endif
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_SLAVE
    if (hi2c->Instance == I2C1)
    {
        g_slave_events |= BSP_I2C_EVT_LISTEN;
    }
#else
    (void)hi2c;
#endif
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
#if BSP_I2C_ROLE == BSP_I2C_ROLE_SLAVE
    if (hi2c->Instance == I2C1)
    {
        g_slave_events |= BSP_I2C_EVT_ERROR;
    }
#else
    (void)hi2c;
#endif
}

/*==============================================================================
 *  HAL I2C MSP: PB6=SCL, PB7=SDA, AF open-drain; event/error IRQs.
 *============================================================================*/
void HAL_I2C_MspInit(I2C_HandleTypeDef *i2c)
{
    GPIO_InitTypeDef gpio = {0};

    if (i2c->Instance == I2C1)
    {
        __HAL_RCC_I2C1_CLK_ENABLE();
        __HAL_RCC_GPIOB_CLK_ENABLE();

        gpio.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
        gpio.Mode  = GPIO_MODE_AF_OD;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(GPIOB, &gpio);

        HAL_NVIC_SetPriority(I2C1_EV_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(I2C1_EV_IRQn);
        HAL_NVIC_SetPriority(I2C1_ER_IRQn, 5, 0);
        HAL_NVIC_EnableIRQ(I2C1_ER_IRQn);
    }
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef *i2c)
{
    if (i2c->Instance == I2C1)
    {
        HAL_NVIC_DisableIRQ(I2C1_EV_IRQn);
        HAL_NVIC_DisableIRQ(I2C1_ER_IRQn);
        __HAL_RCC_I2C1_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIOB, GPIO_PIN_6 | GPIO_PIN_7);
    }
}

/* end of file */
