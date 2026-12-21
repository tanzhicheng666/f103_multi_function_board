/**
 ******************************************************************************
 * @file    bsp_spi.c
 * @brief   SPI2 driver with runtime master / slave role and format selection.
 *
 *          PB13=SCK, PB14=MISO, PB15=MOSI, PB12=NSS/CS. 8-bit, mode 0..3.
 *
 *          Master: PB12 software chip select (push-pull, idle high).
 *          Slave : PB12 hardware NSS input with EXTI12 on both edges. A CS
 *                  rising edge ends the frame; bytes clocked by the master
 *                  are collected one by one in SPI2_IRQHandler, so any frame
 *                  length from 1 to 64 bytes is supported. The reply buffer
 *                  is always offered from byte 0 (bytes past its length are
 *                  0xFF).
 *
 *          Keil / HAL note: the slave path drives the SPI2 registers
 *          directly (RXNE/TXE interrupts); HAL is used for init/deinit and
 *          for the blocking master transfer. SPI2_IRQHandler therefore calls
 *          bsp_spi_irq_handler() instead of HAL_SPI_IRQHandler().
 *
 * @author  Tim
 * @date    2026-12-19
 ******************************************************************************
 */
#include "bsp_spi.h"
#include <string.h>

SPI_HandleTypeDef hspi2;

/* ---- Runtime configuration ---- */
static uint8_t g_initialized;
static uint8_t g_role = BSP_SPI_ROLE_MASTER;
static uint8_t g_mode = BSP_SPI_MODE_0;
static uint8_t g_presc = 4U;          /* /32 -> 1.125 MHz on 36 MHz APB1 */
static uint8_t g_firstbit = BSP_SPI_FIRSTBIT_MSB;
static uint8_t g_last_error;

/* ---- Slave buffers / frame state ---- */
static uint8_t g_slave_tx[BSP_SPI_DATA_MAX];
static uint8_t g_slave_rx[BSP_SPI_DATA_MAX];
static uint8_t g_slave_last_rx[BSP_SPI_DATA_MAX];
static uint8_t g_slave_sent[BSP_SPI_DATA_MAX];
static uint8_t g_slave_regs[BSP_SPI_SLAVE_MEM_SIZE];
static uint8_t g_slave_regs_ready;
static uint8_t g_slave_mode = BSP_SPI_SLAVE_MODE_REG;
static volatile uint8_t g_slave_op;          /* 0x02 write / 0x03 read     */
static volatile uint8_t g_slave_read_addr;   /* next register to send      */
static volatile uint8_t g_slave_write_addr;  /* next register to receive   */
static volatile uint16_t g_slave_rx_count;
static volatile uint16_t g_slave_tx_index;
static volatile uint16_t g_slave_last_rx_len;
static volatile uint16_t g_slave_last_tx_len;
static volatile uint8_t g_slave_events;
static volatile uint8_t g_slave_overflow;
static volatile uint8_t g_slave_armed;

static const uint32_t g_presc_table[BSP_SPI_PRESC_COUNT] =
{
    SPI_BAUDRATEPRESCALER_2,
    SPI_BAUDRATEPRESCALER_4,
    SPI_BAUDRATEPRESCALER_8,
    SPI_BAUDRATEPRESCALER_16,
    SPI_BAUDRATEPRESCALER_32,
    SPI_BAUDRATEPRESCALER_64,
    SPI_BAUDRATEPRESCALER_128,
    SPI_BAUDRATEPRESCALER_256
};

#define BSP_SPI_CS_PORT   GPIOB
#define BSP_SPI_CS_PIN    GPIO_PIN_12

/*==============================================================================
 *  Function: static volatile uint8_t *spi_dr(void)
 *  brief:    8-bit access pointer to the SPI2 data register.
 *============================================================================*/
static volatile uint8_t *spi_dr(void)
{
    return (volatile uint8_t *)&hspi2.Instance->DR;
}

/*==============================================================================
 *  Function: static void slave_prepare_frame(void)
 *  brief:    Reset the slave frame counters, preload TX byte 0 and enable
 *            the SPI2 receive / transmit interrupts.
 *============================================================================*/
static void slave_prepare_frame(void)
{
    __HAL_SPI_DISABLE_IT(&hspi2, SPI_IT_RXNE | SPI_IT_TXE | SPI_IT_ERR);
    __HAL_SPI_DISABLE(&hspi2);
    (void)*spi_dr();                      /* flush RX data register */
    (void)hspi2.Instance->SR;             /* clear OVR after DR read */

    g_slave_rx_count = 0U;
    g_slave_overflow = 0U;
    g_slave_op = 0U;
    g_slave_read_addr = BSP_SPI_SLAVE_MEM_SIZE;
    g_slave_write_addr = BSP_SPI_SLAVE_MEM_SIZE;

    __HAL_SPI_ENABLE(&hspi2);
    if (g_slave_mode == BSP_SPI_SLAVE_MODE_REG)
    {
        g_slave_sent[0] = 0xFFU;
        *spi_dr() = 0xFFU;
    }
    else
    {
        g_slave_sent[0] = g_slave_tx[0];
        *spi_dr() = g_slave_tx[0];
    }
    g_slave_tx_index = 1U;
    __HAL_SPI_ENABLE_IT(&hspi2, SPI_IT_RXNE | SPI_IT_TXE | SPI_IT_ERR);
    g_slave_armed = 1U;
}

/*==============================================================================
 *  Function: int bsp_spi_configure(uint8_t role, uint8_t mode,
 *                                  uint8_t presc_code, uint8_t firstbit)
 *  brief:    Runtime role / format switch: DeInit -> Init. In slave mode the
 *            first frame is armed with an all-0xFF reply buffer.
 *  Return:   0 = OK, -1 = error (see bsp_spi_get_last_error).
 *============================================================================*/
int bsp_spi_configure(uint8_t role, uint8_t mode, uint8_t presc_code,
                      uint8_t firstbit)
{
    if ((role != BSP_SPI_ROLE_MASTER) && (role != BSP_SPI_ROLE_SLAVE))
    {
        g_last_error = BSP_SPI_ERR_PARAM;
        return -1;
    }
    if ((mode > BSP_SPI_MODE_3) || (presc_code >= BSP_SPI_PRESC_COUNT) ||
        (firstbit > BSP_SPI_FIRSTBIT_LSB))
    {
        g_last_error = BSP_SPI_ERR_PARAM;
        return -1;
    }

    if (g_initialized != 0U)
    {
        g_slave_armed = 0U;
        (void)HAL_SPI_DeInit(&hspi2);
        g_initialized = 0U;
    }

    g_role = role;
    g_mode = mode;
    g_presc = presc_code;
    g_firstbit = firstbit;
    g_slave_events = 0U;
    g_slave_rx_count = 0U;
    g_slave_tx_index = 0U;
    g_slave_last_rx_len = 0U;
    g_slave_last_tx_len = 0U;
    memset(g_slave_tx, 0xFF, sizeof(g_slave_tx));
    memset(g_slave_rx, 0U, sizeof(g_slave_rx));
    memset(g_slave_last_rx, 0U, sizeof(g_slave_last_rx));
    memset(g_slave_sent, 0xFF, sizeof(g_slave_sent));
    if (g_slave_regs_ready == 0U)
    {
        memset(g_slave_regs, 0xFF, sizeof(g_slave_regs));
        g_slave_regs_ready = 1U;
    }

    hspi2.Instance = SPI2;
    if (role == BSP_SPI_ROLE_SLAVE)
    {
        hspi2.Init.Mode = SPI_MODE_SLAVE;
        hspi2.Init.NSS = SPI_NSS_HARD_INPUT;
    }
    else
    {
        hspi2.Init.Mode = SPI_MODE_MASTER;
        hspi2.Init.NSS = SPI_NSS_SOFT;
    }
    hspi2.Init.Direction = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity = ((mode & 0x02U) != 0U) ?
                             SPI_POLARITY_HIGH : SPI_POLARITY_LOW;
    hspi2.Init.CLKPhase = ((mode & 0x01U) != 0U) ?
                          SPI_PHASE_2EDGE : SPI_PHASE_1EDGE;
    hspi2.Init.BaudRatePrescaler = g_presc_table[presc_code];
    hspi2.Init.FirstBit = (firstbit == BSP_SPI_FIRSTBIT_LSB) ?
                          SPI_FIRSTBIT_LSB : SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial = 10U;

    if (HAL_SPI_Init(&hspi2) != HAL_OK)
    {
        g_last_error = BSP_SPI_ERR_BUS;
        return -1;
    }

    /* Discard stale RX data left by a previous role (a slave build keeps
       its preloaded TX byte in DR; reading it as master corrupts byte 0). */
    (void)*spi_dr();
    (void)hspi2.Instance->SR;

    if (role == BSP_SPI_ROLE_MASTER)
    {
        HAL_GPIO_WritePin(BSP_SPI_CS_PORT, BSP_SPI_CS_PIN, GPIO_PIN_SET);
    }
    else
    {
        slave_prepare_frame();
    }

    g_last_error = BSP_SPI_ERR_NONE;
    g_initialized = 1U;
    return 0;
}

/*==============================================================================
 *  Function: void bsp_spi_deinit(void)
 *  brief:    Release SPI2, its GPIO, SPI2 IRQ and the EXTI line.
 *============================================================================*/
void bsp_spi_deinit(void)
{
    if (g_initialized != 0U)
    {
        g_slave_armed = 0U;
        (void)HAL_SPI_DeInit(&hspi2);
        g_initialized = 0U;
    }
    g_slave_events = 0U;
    g_slave_rx_count = 0U;
    g_slave_tx_index = 0U;
}

uint8_t bsp_spi_get_role(void)
{
    return g_role;
}

uint8_t bsp_spi_get_mode(void)
{
    return g_mode;
}

uint8_t bsp_spi_get_presc(void)
{
    return g_presc;
}

uint8_t bsp_spi_get_firstbit(void)
{
    return g_firstbit;
}

uint8_t bsp_spi_get_last_error(void)
{
    return g_last_error;
}

uint8_t bsp_spi_is_ready(void)
{
    return (g_initialized != 0U) ? 1U : 0U;
}

uint8_t bsp_spi_slave_is_armed(void)
{
    if ((g_initialized == 0U) || (g_role != BSP_SPI_ROLE_SLAVE))
    {
        return 0U;
    }
    return g_slave_armed;
}

/*==============================================================================
 *  Master API
 *============================================================================*/
int bsp_spi_master_xfer(const uint8_t *tx, uint8_t *rx, uint16_t len,
                        uint32_t timeout_ms)
{
    HAL_StatusTypeDef status;

    if ((g_initialized == 0U) || (g_role != BSP_SPI_ROLE_MASTER))
    {
        g_last_error = BSP_SPI_ERR_STATE;
        return -1;
    }
    if ((tx == NULL) || (rx == NULL) || (len == 0U) ||
        (len > BSP_SPI_DATA_MAX))
    {
        g_last_error = BSP_SPI_ERR_PARAM;
        return -1;
    }
    if (hspi2.State != HAL_SPI_STATE_READY)
    {
        g_last_error = BSP_SPI_ERR_BUS;
        return -1;
    }

    /* Flush a stale byte left in the receive register by a previous slave
       role: with SPE=0 a DR read does not clear RXNE, so enable the
       peripheral first, then read DR followed by SR. */
    if ((hspi2.Instance->CR1 & SPI_CR1_SPE) == 0U)
    {
        __HAL_SPI_ENABLE(&hspi2);
    }
    (void)*spi_dr();
    (void)hspi2.Instance->SR;

    HAL_GPIO_WritePin(BSP_SPI_CS_PORT, BSP_SPI_CS_PIN, GPIO_PIN_RESET);
    status = HAL_SPI_TransmitReceive(&hspi2, (uint8_t *)tx, rx, len,
                                     timeout_ms);
    HAL_GPIO_WritePin(BSP_SPI_CS_PORT, BSP_SPI_CS_PIN, GPIO_PIN_SET);

    if (status != HAL_OK)
    {
        g_last_error = (status == HAL_TIMEOUT) ?
                       BSP_SPI_ERR_TIMEOUT : BSP_SPI_ERR_BUS;
        return -1;
    }
    g_last_error = BSP_SPI_ERR_NONE;
    return 0;
}

/*==============================================================================
 *  Slave API
 *============================================================================*/
int bsp_spi_slave_start(const uint8_t *tx, uint16_t tx_len)
{
    if ((g_initialized == 0U) || (g_role != BSP_SPI_ROLE_SLAVE))
    {
        g_last_error = BSP_SPI_ERR_STATE;
        return -1;
    }
    if ((tx == NULL) || (tx_len == 0U) || (tx_len > BSP_SPI_DATA_MAX))
    {
        g_last_error = BSP_SPI_ERR_PARAM;
        return -1;
    }

    memset(g_slave_tx, 0xFF, sizeof(g_slave_tx));
    memcpy(g_slave_tx, tx, tx_len);
    g_slave_events = 0U;
    g_slave_last_rx_len = 0U;
    g_slave_last_tx_len = 0U;
    slave_prepare_frame();
    g_last_error = BSP_SPI_ERR_NONE;
    return 0;
}

int bsp_spi_slave_update_tx(const uint8_t *tx, uint16_t tx_len)
{
    uint32_t primask;

    if ((g_initialized == 0U) || (g_role != BSP_SPI_ROLE_SLAVE))
    {
        g_last_error = BSP_SPI_ERR_STATE;
        return -1;
    }
    if ((tx == NULL) || (tx_len == 0U) || (tx_len > BSP_SPI_DATA_MAX))
    {
        g_last_error = BSP_SPI_ERR_PARAM;
        return -1;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    memset(g_slave_tx, 0xFF, sizeof(g_slave_tx));
    memcpy(g_slave_tx, tx, tx_len);
    /* Byte 0 was already preloaded into DR when the slave was armed. If no
       frame is in progress, reload it so the next frame starts with the new
       byte 0 (otherwise the stale preload, e.g. 0xFF, shifts out first and
       the remaining bytes come from index 1, giving FF 02 03 04). */
    if ((g_slave_mode == BSP_SPI_SLAVE_MODE_RAW) &&
        (g_slave_rx_count == 0U))
    {
        slave_prepare_frame();
    }
    __set_PRIMASK(primask);
    g_last_error = BSP_SPI_ERR_NONE;
    return 0;
}

uint8_t bsp_spi_slave_get_event(void)
{
    uint32_t primask;
    uint8_t events;

    primask = __get_PRIMASK();
    __disable_irq();
    events = g_slave_events;
    g_slave_events = 0U;
    __set_PRIMASK(primask);
    return events;
}

uint16_t bsp_spi_slave_get_rx_count(void)
{
    return g_slave_last_rx_len;
}

uint16_t bsp_spi_slave_get_tx_count(void)
{
    return g_slave_last_tx_len;
}

const uint8_t *bsp_spi_slave_get_rx_data(void)
{
    return g_slave_last_rx;
}

const uint8_t *bsp_spi_slave_get_tx_data(void)
{
    if (g_slave_mode == BSP_SPI_SLAVE_MODE_REG)
    {
        return g_slave_sent;
    }
    return g_slave_tx;
}

int bsp_spi_slave_set_mode(uint8_t mode)
{
    uint32_t primask;

    if ((mode != BSP_SPI_SLAVE_MODE_RAW) && (mode != BSP_SPI_SLAVE_MODE_REG))
    {
        g_last_error = BSP_SPI_ERR_PARAM;
        return -1;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    g_slave_mode = mode;
    if ((g_initialized != 0U) && (g_role == BSP_SPI_ROLE_SLAVE))
    {
        g_slave_events = 0U;
        g_slave_last_rx_len = 0U;
        g_slave_last_tx_len = 0U;
        slave_prepare_frame();
    }
    __set_PRIMASK(primask);
    g_last_error = BSP_SPI_ERR_NONE;
    return 0;
}

uint8_t bsp_spi_slave_get_mode(void)
{
    return g_slave_mode;
}

int bsp_spi_slave_set_mem(uint16_t offset, const uint8_t *data, uint16_t len)
{
    uint32_t primask;

    if ((g_initialized == 0U) || (g_role != BSP_SPI_ROLE_SLAVE))
    {
        g_last_error = BSP_SPI_ERR_STATE;
        return -1;
    }
    if ((data == NULL) || (len == 0U) ||
        (offset >= BSP_SPI_SLAVE_MEM_SIZE) ||
        (((uint32_t)offset + (uint32_t)len) > BSP_SPI_SLAVE_MEM_SIZE))
    {
        g_last_error = BSP_SPI_ERR_PARAM;
        return -1;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(&g_slave_regs[offset], data, len);
    __set_PRIMASK(primask);
    g_last_error = BSP_SPI_ERR_NONE;
    return 0;
}

void bsp_spi_slave_copy_mem(uint8_t *dst)
{
    uint32_t primask;

    if (dst == NULL)
    {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(dst, g_slave_regs, BSP_SPI_SLAVE_MEM_SIZE);
    __set_PRIMASK(primask);
}

/*==============================================================================
 *  SPI2 interrupt: slave byte-by-byte transfer.
 *============================================================================*/
void bsp_spi_irq_handler(void)
{
    volatile uint8_t *dr;
    uint32_t sr;
    uint32_t cr2;
    uint8_t value;

    if ((g_initialized == 0U) || (g_role != BSP_SPI_ROLE_SLAVE))
    {
        return;
    }
    cr2 = hspi2.Instance->CR2;
    if ((cr2 & (SPI_CR2_RXNEIE | SPI_CR2_TXEIE | SPI_CR2_ERRIE)) == 0U)
    {
        return;
    }

    dr = spi_dr();
    sr = hspi2.Instance->SR;

    if ((sr & SPI_SR_OVR) != 0U)
    {
        g_slave_overflow = 1U;
        g_slave_events |= BSP_SPI_EVT_ERROR;
        if ((sr & SPI_SR_RXNE) != 0U)
        {
            uint16_t rx_index = g_slave_rx_count;

            value = *dr;
            (void)hspi2.Instance->SR;
            if (rx_index < BSP_SPI_DATA_MAX)
            {
                g_slave_rx[rx_index] = value;
                g_slave_rx_count++;
                if (g_slave_mode == BSP_SPI_SLAVE_MODE_REG)
                {
                    if (rx_index == 0U)
                    {
                        g_slave_op = value;
                        g_slave_read_addr = BSP_SPI_SLAVE_MEM_SIZE;
                        g_slave_write_addr = BSP_SPI_SLAVE_MEM_SIZE;
                    }
                    else if (rx_index == 1U)
                    {
                        if (value < BSP_SPI_SLAVE_MEM_SIZE)
                        {
                            g_slave_read_addr = value;
                            g_slave_write_addr = value;
                        }
                    }
                    else if ((g_slave_op == BSP_SPI_OP_WRITE_REGS) &&
                             (g_slave_write_addr < BSP_SPI_SLAVE_MEM_SIZE))
                    {
                        g_slave_regs[g_slave_write_addr] = value;
                        g_slave_write_addr++;
                    }
                }
            }
        }
        else
        {
            (void)hspi2.Instance->SR;
        }
        sr = hspi2.Instance->SR;
    }

    if ((sr & SPI_SR_RXNE) != 0U)
    {
        uint16_t rx_index = g_slave_rx_count;

        value = *dr;
        (void)hspi2.Instance->SR;
        if (rx_index < BSP_SPI_DATA_MAX)
        {
            g_slave_rx[rx_index] = value;
            g_slave_rx_count++;
        }
        else
        {
            g_slave_overflow = 1U;
            g_slave_events |= BSP_SPI_EVT_ERROR;
        }

        if (g_slave_mode == BSP_SPI_SLAVE_MODE_REG)
        {
            if (rx_index == 0U)
            {
                g_slave_op = value;
                g_slave_read_addr = BSP_SPI_SLAVE_MEM_SIZE;
                g_slave_write_addr = BSP_SPI_SLAVE_MEM_SIZE;
            }
            else if (rx_index == 1U)
            {
                if (value < BSP_SPI_SLAVE_MEM_SIZE)
                {
                    g_slave_read_addr = value;
                    g_slave_write_addr = value;
                }
            }
            else if ((g_slave_op == BSP_SPI_OP_WRITE_REGS) &&
                     (g_slave_write_addr < BSP_SPI_SLAVE_MEM_SIZE))
            {
                g_slave_regs[g_slave_write_addr] = value;
                g_slave_write_addr++;
            }
        }
        sr = hspi2.Instance->SR;
    }

    if (((sr & SPI_SR_TXE) != 0U) && ((cr2 & SPI_CR2_TXEIE) != 0U))
    {
        uint8_t next = 0xFFU;

        if (g_slave_mode == BSP_SPI_SLAVE_MODE_REG)
        {
            if ((g_slave_op == BSP_SPI_OP_READ_REGS) &&
                (g_slave_tx_index >= 3U) &&
                (g_slave_read_addr < BSP_SPI_SLAVE_MEM_SIZE))
            {
                next = g_slave_regs[g_slave_read_addr];
                g_slave_read_addr++;
            }
        }
        else if (g_slave_tx_index < BSP_SPI_DATA_MAX)
        {
            next = g_slave_tx[g_slave_tx_index];
        }

        if (g_slave_tx_index < BSP_SPI_DATA_MAX)
        {
            g_slave_sent[g_slave_tx_index] = next;
        }
        *dr = next;
        g_slave_tx_index++;
    }
}

/*==============================================================================
 *  EXTI15_10 interrupt: slave CS edges (PB12). Rising edge ends the frame.
 *============================================================================*/
void bsp_spi_exti_handler(void)
{
    uint8_t value;
    uint16_t count;
    uint16_t i;

    if ((EXTI->PR & BSP_SPI_CS_PIN) == 0U)
    {
        return;
    }
    __HAL_GPIO_EXTI_CLEAR_IT(BSP_SPI_CS_PIN);

    if ((g_initialized == 0U) || (g_role != BSP_SPI_ROLE_SLAVE))
    {
        return;
    }
    if (HAL_GPIO_ReadPin(BSP_SPI_CS_PORT, BSP_SPI_CS_PIN) == GPIO_PIN_RESET)
    {
        return;                       /* falling edge: frame is starting */
    }

    /* Rising edge: catch a byte whose RXNE has not been serviced yet. */
    if ((hspi2.Instance->SR & SPI_SR_RXNE) != 0U)
    {
        uint16_t rx_index = g_slave_rx_count;

        value = *spi_dr();
        (void)hspi2.Instance->SR;
        if (rx_index < BSP_SPI_DATA_MAX)
        {
            g_slave_rx[rx_index] = value;
            g_slave_rx_count++;
            if (g_slave_mode == BSP_SPI_SLAVE_MODE_REG)
            {
                if (rx_index == 0U)
                {
                    g_slave_op = value;
                    g_slave_read_addr = BSP_SPI_SLAVE_MEM_SIZE;
                    g_slave_write_addr = BSP_SPI_SLAVE_MEM_SIZE;
                }
                else if (rx_index == 1U)
                {
                    if (value < BSP_SPI_SLAVE_MEM_SIZE)
                    {
                        g_slave_read_addr = value;
                        g_slave_write_addr = value;
                    }
                }
                else if ((g_slave_op == BSP_SPI_OP_WRITE_REGS) &&
                         (g_slave_write_addr < BSP_SPI_SLAVE_MEM_SIZE))
                {
                    g_slave_regs[g_slave_write_addr] = value;
                    g_slave_write_addr++;
                }
            }
        }
        else
        {
            g_slave_overflow = 1U;
        }
    }

    __HAL_SPI_DISABLE_IT(&hspi2, SPI_IT_RXNE | SPI_IT_TXE | SPI_IT_ERR);
    __HAL_SPI_DISABLE(&hspi2);
    (void)*spi_dr();
    (void)hspi2.Instance->SR;

    count = g_slave_rx_count;
    if (count > BSP_SPI_DATA_MAX)
    {
        count = BSP_SPI_DATA_MAX;
    }
    if (count > 0U)
    {
        for (i = 0U; i < count; i++)
        {
            g_slave_last_rx[i] = g_slave_rx[i];
        }
        g_slave_last_rx_len = count;
        g_slave_last_tx_len = count;
        g_slave_events |= (BSP_SPI_EVT_RX_DONE | BSP_SPI_EVT_TX_DONE);
        if (g_slave_overflow != 0U)
        {
            g_slave_events |= BSP_SPI_EVT_ERROR;
        }
    }

    slave_prepare_frame();
}

/*==============================================================================
 *  HAL SPI MSP: role-dependent pins / IRQ / EXTI.
 *============================================================================*/
void HAL_SPI_MspInit(SPI_HandleTypeDef *hspi)
{
    GPIO_InitTypeDef gpio = {0};

    if (hspi->Instance == SPI2)
    {
        __HAL_RCC_SPI2_CLK_ENABLE();
        /* Reset SPI2 registers so a stale preloaded slave TX byte (DR full,
           TXE=0) cannot be shifted out as byte 0 after a role switch. */
        RCC->APB1RSTR |= RCC_APB1RSTR_SPI2RST;
        RCC->APB1RSTR &= ~RCC_APB1RSTR_SPI2RST;
        __HAL_RCC_GPIOB_CLK_ENABLE();

        if (g_role == BSP_SPI_ROLE_SLAVE)
        {
            /* NSS (pull-up keeps it inactive when no master is attached),
               SCK and MOSI are inputs driven by the master. */
            gpio.Pin = GPIO_PIN_12;
            gpio.Mode = GPIO_MODE_INPUT;
            gpio.Pull = GPIO_PULLUP;
            HAL_GPIO_Init(GPIOB, &gpio);

            /* Pull-ups keep SCK/MOSI inactive when the master is powered
               off / disconnected, reducing noise-triggered fake clocks. */
            gpio.Pin = GPIO_PIN_13 | GPIO_PIN_15;
            gpio.Mode = GPIO_MODE_INPUT;
            gpio.Pull = GPIO_PULLUP;
            HAL_GPIO_Init(GPIOB, &gpio);

            /* MISO is driven by the slave. */
            gpio.Pin = GPIO_PIN_14;
            gpio.Mode = GPIO_MODE_AF_PP;
            gpio.Speed = GPIO_SPEED_FREQ_HIGH;
            HAL_GPIO_Init(GPIOB, &gpio);

            /* EXTI line 12 on PB12, both edges. */
            __HAL_RCC_AFIO_CLK_ENABLE();
            AFIO->EXTICR[3] = (AFIO->EXTICR[3] & ~0x000FU) | 0x0001U;
            EXTI->IMR |= BSP_SPI_CS_PIN;
            EXTI->RTSR |= BSP_SPI_CS_PIN;
            EXTI->FTSR |= BSP_SPI_CS_PIN;
            __HAL_GPIO_EXTI_CLEAR_IT(BSP_SPI_CS_PIN);
            HAL_NVIC_SetPriority(EXTI15_10_IRQn, 6, 0);
            HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

            HAL_NVIC_SetPriority(SPI2_IRQn, 5, 0);
            HAL_NVIC_EnableIRQ(SPI2_IRQn);
        }
        else
        {
            /* PB12 is a software chip select: push-pull output, idle high. */
            gpio.Pin = GPIO_PIN_12;
            gpio.Mode = GPIO_MODE_OUTPUT_PP;
            gpio.Speed = GPIO_SPEED_FREQ_HIGH;
            HAL_GPIO_Init(GPIOB, &gpio);
            HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET);

            /* SCK and MOSI are alternate-function push-pull outputs. */
            gpio.Pin = GPIO_PIN_13 | GPIO_PIN_15;
            gpio.Mode = GPIO_MODE_AF_PP;
            gpio.Speed = GPIO_SPEED_FREQ_HIGH;
            HAL_GPIO_Init(GPIOB, &gpio);

            /* MISO is an input on the master. */
            gpio.Pin = GPIO_PIN_14;
            gpio.Mode = GPIO_MODE_INPUT;
            gpio.Pull = GPIO_NOPULL;
            HAL_GPIO_Init(GPIOB, &gpio);
        }
    }
}

void HAL_SPI_MspDeInit(SPI_HandleTypeDef *hspi)
{
    if (hspi->Instance == SPI2)
    {
        if (g_role == BSP_SPI_ROLE_SLAVE)
        {
            EXTI->IMR &= ~BSP_SPI_CS_PIN;
            EXTI->RTSR &= ~BSP_SPI_CS_PIN;
            EXTI->FTSR &= ~BSP_SPI_CS_PIN;
            __HAL_GPIO_EXTI_CLEAR_IT(BSP_SPI_CS_PIN);
            HAL_NVIC_DisableIRQ(EXTI15_10_IRQn);
            HAL_NVIC_DisableIRQ(SPI2_IRQn);
        }
        __HAL_RCC_SPI2_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIOB, GPIO_PIN_12 | GPIO_PIN_13 |
                              GPIO_PIN_14 | GPIO_PIN_15);
    }
}

/* end of file */
