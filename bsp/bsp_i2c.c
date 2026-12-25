/**
 ******************************************************************************
 * @file    bsp_i2c.c
 * @brief   I2C1 driver with runtime master / slave role selection.
 *
 *          PB6=SCL, PB7=SDA, AF open-drain. Board has 4.7k pull-ups to 3.3V.
 *
 *          Master: blocking HAL_I2C_Master_Transmit/Receive, and a combined
 *          write-read path. The write phase is a 1 or 2 byte register address
 *          sent with HAL_I2C_Mem_Read so the bus uses a repeated start.
 *          Slave : HAL listen mode. HAL_I2C_AddrCallback chooses RX or TX
 *          depending on the master's direction; one fixed RX buffer and one
 *          fixed TX buffer (full 64 bytes, padded by the app) are supplied by
 *          the app so a master over-read does not stall the bus.
 *
 * @author  Tim
 * @date    2026-12-18
 ******************************************************************************
 */
#include "bsp_i2c.h"
#include <string.h>

I2C_HandleTypeDef hi2c1;

/* ---- Slave register file: 64 bytes, 8-bit register pointer ---- */
#define BSP_I2C_SLAVE_MEM_SIZE   64U

/* ---- Master: attempts per transfer on bus errors (not on NACK) ---- */
#define BSP_I2C_MASTER_RETRY     2U

/* ---- Runtime configuration ---- */
static uint8_t  g_initialized;
static uint8_t  g_role = BSP_I2C_ROLE_MASTER;
static uint32_t g_speed_hz = BSP_I2C_SPEED_HZ;
static uint8_t  g_own_addr7 = BSP_I2C_SLAVE_ADDR7;
static uint8_t  g_last_error;

/* ---- Slave runtime state ---- */
static uint8_t        *g_slave_rx;
static uint16_t        g_slave_rx_len;
static volatile uint16_t g_slave_rx_count;
static uint8_t         g_slave_regs[BSP_I2C_SLAVE_MEM_SIZE];
static uint8_t         g_slave_regs_ready;
static uint8_t         g_slave_tx_win[BSP_I2C_SLAVE_MEM_SIZE];
static const uint8_t  * volatile g_slave_tx_active;
static volatile uint16_t g_slave_tx_count;
static volatile uint8_t g_slave_events;
static volatile uint8_t g_slave_dir;          /* 0 none, 1 rx, 2 tx */
static volatile uint16_t g_slave_reg_ptr;
static volatile uint8_t g_slave_write_applied;

/*==============================================================================
 *  Function: static uint8_t map_hal_error(HAL_StatusTypeDef status,
 *                                         uint32_t error_code)
 *  brief:    Translate HAL status/error flags into a protocol error code.
 *============================================================================*/
static uint8_t map_hal_error(HAL_StatusTypeDef status, uint32_t error_code)
{
    if (status == HAL_OK)
    {
        return BSP_I2C_ERR_NONE;
    }
    if ((error_code & HAL_I2C_ERROR_AF) != 0U)
    {
        return BSP_I2C_ERR_NACK;
    }
    if ((status == HAL_TIMEOUT) || ((error_code & HAL_I2C_ERROR_TIMEOUT) != 0U))
    {
        return BSP_I2C_ERR_TIMEOUT;
    }
    if ((error_code & (HAL_I2C_ERROR_BERR | HAL_I2C_ERROR_ARLO |
                       HAL_I2C_ERROR_OVR)) != 0U)
    {
        return BSP_I2C_ERR_BUS;
    }
    return BSP_I2C_ERR_BUS;
}

/*==============================================================================
 *  Function: int bsp_i2c_configure(uint8_t role, uint32_t speed_hz,
 *                                  uint8_t own_addr7)
 *  brief:    Runtime role/config switch. First call after power-up or after
 *            bsp_i2c_deinit(): full Init with MspInit. Later calls: soft
 *            reconfig that keeps the I2C clock, GPIO and NVIC untouched
 *            (HAL_I2C_Init only SWRSTs and reprograms the registers), so
 *            PB6/PB7 are never re-driven and the bus sees no glitch.
 *            Also resets slave events/buffers. Returns 0 on success.
 *============================================================================*/
int bsp_i2c_configure(uint8_t role, uint32_t speed_hz, uint8_t own_addr7)
{
    if ((role != BSP_I2C_ROLE_MASTER) && (role != BSP_I2C_ROLE_SLAVE))
    {
        g_last_error = BSP_I2C_ERR_PARAM;
        return -1;
    }
    if (own_addr7 >= 0x78U)
    {
        g_last_error = BSP_I2C_ERR_PARAM;
        return -1;
    }

    if (g_initialized != 0U)
    {
        /* Soft reconfig: do NOT HAL_I2C_DeInit() here. A full DeInit/Init
           calls MspDeInit/MspInit, which toggles PB6/PB7 and glitches the
           bus (BUG-002 root cause). Keep State != RESET so the following
           HAL_I2C_Init() skips MspInit and only does SWRST + reprogram. */
        hi2c1.State = HAL_I2C_STATE_READY;
    }

    g_slave_rx = NULL;
    g_slave_rx_len = 0U;
    g_slave_rx_count = 0U;
    if (g_slave_regs_ready == 0U)
    {
        memset(g_slave_regs, 0xFF, sizeof(g_slave_regs));
        g_slave_regs_ready = 1U;
    }
    memset(g_slave_tx_win, 0xFF, sizeof(g_slave_tx_win));
    g_slave_tx_active = NULL;
    g_slave_tx_count = 0U;
    g_slave_events = 0U;
    g_slave_dir = 0U;
    g_slave_reg_ptr = 0U;
    g_slave_write_applied = 0U;

    hi2c1.Instance = I2C1;
    hi2c1.Init.ClockSpeed = speed_hz;
    hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
    hi2c1.Init.OwnAddress1 = (uint16_t)((uint16_t)own_addr7 << 1);
    hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
    hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
    hi2c1.Init.OwnAddress2 = 0U;
    hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
    hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        g_last_error = BSP_I2C_ERR_BUS;
        return -1;
    }

    g_role = role;
    g_speed_hz = speed_hz;
    g_own_addr7 = own_addr7;
    g_last_error = BSP_I2C_ERR_NONE;
    g_initialized = 1U;
    return 0;
}

/*==============================================================================
 *  Function: void bsp_i2c_init(void)
 *  brief:    Legacy init with compile-time defaults.
 *============================================================================*/
void bsp_i2c_init(void)
{
    (void)bsp_i2c_configure(BSP_I2C_ROLE_MASTER, BSP_I2C_SPEED_HZ,
                           BSP_I2C_SLAVE_ADDR7);
}

/*==============================================================================
 *  Function: void bsp_i2c_deinit(void)
 *  brief:    Release I2C1 and its GPIO.
 *============================================================================*/
void bsp_i2c_deinit(void)
{
    if (g_initialized != 0U)
    {
        (void)HAL_I2C_DeInit(&hi2c1);
        g_initialized = 0U;
    }
    g_slave_rx = NULL;
    g_slave_rx_len = 0U;
    g_slave_tx_active = NULL;
    g_slave_events = 0U;
    g_slave_dir = 0U;
    g_slave_reg_ptr = 0U;
    g_slave_write_applied = 0U;
}

uint8_t bsp_i2c_get_role(void)
{
    return g_role;
}

uint32_t bsp_i2c_get_speed(void)
{
    return g_speed_hz;
}

uint8_t bsp_i2c_get_own_addr(void)
{
    return g_own_addr7;
}

uint8_t bsp_i2c_get_last_error(void)
{
    return g_last_error;
}

uint8_t bsp_i2c_is_ready(void)
{
    return (g_initialized != 0U &&
            hi2c1.State == HAL_I2C_STATE_READY) ? 1U : 0U;
}

/*==============================================================================
 *  Function: void bsp_i2c_master_prepare(void)
 *  brief:    Clear a stale BUSY flag (SCL/SDA both released) or a non-READY
 *            HAL state before a master transfer. A peer's pin re-init can
 *            glitch the bus and leave BUSY latched; HAL would otherwise
 *            time out before generating START.
 *============================================================================*/
void bsp_i2c_master_prepare(void)
{
    uint8_t lines_idle;
    uint8_t stale;

    if ((g_initialized == 0U) || (g_role != BSP_I2C_ROLE_MASTER))
    {
        return;
    }
    lines_idle = (uint8_t)((HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_SET) &&
                           (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_6) == GPIO_PIN_SET));
    stale = (uint8_t)((__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BUSY) != RESET) ||
                      (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_BERR) != RESET) ||
                      (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_ARLO) != RESET) ||
                      (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_OVR) != RESET) ||
                      (__HAL_I2C_GET_FLAG(&hi2c1, I2C_FLAG_AF) != RESET) ||
                      ((hi2c1.Instance->CR1 & I2C_CR1_SWRST) != 0U));
    if ((hi2c1.State != HAL_I2C_STATE_READY) ||
        ((stale != 0U) && (lines_idle != 0U)))
    {
        bsp_i2c_recover();
    }
}

/*==============================================================================
 *  Master API
 *============================================================================*/
int bsp_i2c_master_write(uint8_t addr7, const uint8_t *data, uint16_t len,
                         uint32_t timeout_ms)
{
    HAL_StatusTypeDef status;
    uint8_t error;
    uint8_t attempt;

    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_MASTER)
    {
        g_last_error = BSP_I2C_ERR_STATE;
        return -1;
    }
    if ((data == NULL) || (len == 0U) || (addr7 > 0x7FU))
    {
        g_last_error = BSP_I2C_ERR_PARAM;
        return -1;
    }

    error = BSP_I2C_ERR_BUS;
    for (attempt = 0U; attempt < BSP_I2C_MASTER_RETRY; attempt++)
    {
        bsp_i2c_master_prepare();
        status = HAL_I2C_Master_Transmit(&hi2c1,
                                         (uint16_t)((uint16_t)addr7 << 1),
                                         (uint8_t *)data, len, timeout_ms);
        error = map_hal_error(status, hi2c1.ErrorCode);
        if (error == BSP_I2C_ERR_NONE)
        {
            break;
        }
        bsp_i2c_recover();
        if (error == BSP_I2C_ERR_NACK)
        {
            break;              /* valid answer from the device */
        }
    }
    g_last_error = error;
    return (error == BSP_I2C_ERR_NONE) ? 0 : -1;
}

int bsp_i2c_master_read(uint8_t addr7, uint8_t *data, uint16_t len,
                        uint32_t timeout_ms)
{
    HAL_StatusTypeDef status;
    uint8_t error;
    uint8_t attempt;

    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_MASTER)
    {
        g_last_error = BSP_I2C_ERR_STATE;
        return -1;
    }
    if ((data == NULL) || (len == 0U) || (addr7 > 0x7FU))
    {
        g_last_error = BSP_I2C_ERR_PARAM;
        return -1;
    }

    error = BSP_I2C_ERR_BUS;
    for (attempt = 0U; attempt < BSP_I2C_MASTER_RETRY; attempt++)
    {
        bsp_i2c_master_prepare();
        status = HAL_I2C_Master_Receive(&hi2c1,
                                        (uint16_t)((uint16_t)addr7 << 1),
                                        data, len, timeout_ms);
        error = map_hal_error(status, hi2c1.ErrorCode);
        if (error == BSP_I2C_ERR_NONE)
        {
            break;
        }
        bsp_i2c_recover();
        if (error == BSP_I2C_ERR_NACK)
        {
            break;              /* valid answer from the device */
        }
    }
    g_last_error = error;
    return (error == BSP_I2C_ERR_NONE) ? 0 : -1;
}

int bsp_i2c_master_write_read(uint8_t addr7,
                              const uint8_t *write_data, uint16_t write_len,
                              uint8_t *read_data, uint16_t read_len,
                              uint32_t timeout_ms)
{
    HAL_StatusTypeDef status;
    uint8_t error;
    uint8_t attempt;
    uint16_t dev_addr;
    uint16_t mem_addr;
    uint16_t mem_size;

    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_MASTER)
    {
        g_last_error = BSP_I2C_ERR_STATE;
        return -1;
    }
    if ((write_data == NULL) || (write_len == 0U) || (write_len > 2U) ||
        (read_data == NULL) || (read_len == 0U) || (addr7 > 0x7FU))
    {
        g_last_error = BSP_I2C_ERR_PARAM;
        return -1;
    }

    dev_addr = (uint16_t)((uint16_t)addr7 << 1);

    if (write_len == 1U)
    {
        mem_addr = write_data[0];
        mem_size = I2C_MEMADD_SIZE_8BIT;
    }
    else
    {
        mem_addr = (uint16_t)(((uint16_t)write_data[0] << 8) |
                              (uint16_t)write_data[1]);
        mem_size = I2C_MEMADD_SIZE_16BIT;
    }
    error = BSP_I2C_ERR_BUS;
    for (attempt = 0U; attempt < BSP_I2C_MASTER_RETRY; attempt++)
    {
        bsp_i2c_master_prepare();
        status = HAL_I2C_Mem_Read(&hi2c1, dev_addr, mem_addr, mem_size,
                                  read_data, read_len, timeout_ms);
        error = map_hal_error(status, hi2c1.ErrorCode);
        if (error == BSP_I2C_ERR_NONE)
        {
            break;
        }
        bsp_i2c_recover();
        if (error == BSP_I2C_ERR_NACK)
        {
            break;              /* valid answer from the device */
        }
    }
    g_last_error = error;
    return (error == BSP_I2C_ERR_NONE) ? 0 : -1;
}

/*==============================================================================
 *  Function: static void slave_apply_write(void)
 *  brief:    Apply a buffered write phase to the register file (once per
 *            transaction). First byte = 8-bit register pointer; 1 byte only
 *            sets the pointer, further bytes are written from that pointer
 *            with auto-increment.
 *============================================================================*/
static void slave_apply_write(void)
{
    uint16_t count;
    uint16_t ptr;
    uint16_t i;

    if ((g_slave_dir != 1U) || (g_slave_write_applied != 0U))
    {
        return;
    }
    g_slave_write_applied = 1U;

    count = g_slave_rx_count;
    if (count == 0U)
    {
        return;
    }

    ptr = (uint16_t)g_slave_rx[0];
    for (i = 1U; i < count; i++)
    {
        if (ptr < BSP_I2C_SLAVE_MEM_SIZE)
        {
            g_slave_regs[ptr] = g_slave_rx[i];
        }
        ptr++;
    }
    g_slave_reg_ptr = ptr;
}

/*==============================================================================
 *  Function: static void slave_build_tx_window(void)
 *  brief:    Build the 64-byte read window starting at the current register
 *            pointer; bytes at register addresses >= 64 are 0xFF.
 *============================================================================*/
static void slave_build_tx_window(void)
{
    uint16_t base = g_slave_reg_ptr;
    uint16_t i;

    for (i = 0U; i < BSP_I2C_SLAVE_MEM_SIZE; i++)
    {
        uint16_t addr = (uint16_t)(base + i);

        g_slave_tx_win[i] = (addr < BSP_I2C_SLAVE_MEM_SIZE) ?
                            g_slave_regs[addr] : 0xFFU;
    }
    g_slave_tx_active = g_slave_tx_win;
}

/*==============================================================================
 *  Slave API
 *============================================================================*/
int bsp_i2c_slave_start(uint8_t *rx_buf, uint16_t rx_len)
{
    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_SLAVE)
    {
        g_last_error = BSP_I2C_ERR_STATE;
        return -1;
    }
    if ((rx_buf == NULL) || (rx_len == 0U))
    {
        g_last_error = BSP_I2C_ERR_PARAM;
        return -1;
    }

    g_slave_rx = rx_buf;
    g_slave_rx_len = rx_len;

    /* Do NOT clear g_slave_events here: the I2C ISR may have set RX_DONE just
       after the task's get_event() and before this re-arm. Events are consumed
       only by bsp_i2c_slave_get_event(). */

    if (HAL_I2C_EnableListen_IT(&hi2c1) != HAL_OK)
    {
        g_last_error = BSP_I2C_ERR_BUS;
        return -1;
    }
    return 0;
}

int bsp_i2c_slave_set_mem(uint16_t offset, const uint8_t *data, uint16_t len)
{
    uint32_t primask;

    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_SLAVE)
    {
        g_last_error = BSP_I2C_ERR_STATE;
        return -1;
    }
    if ((data == NULL) || (len == 0U) ||
        (offset >= BSP_I2C_SLAVE_MEM_SIZE) ||
        (((uint32_t)offset + (uint32_t)len) > BSP_I2C_SLAVE_MEM_SIZE))
    {
        g_last_error = BSP_I2C_ERR_PARAM;
        return -1;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(&g_slave_regs[offset], data, len);
    __set_PRIMASK(primask);
    g_last_error = BSP_I2C_ERR_NONE;
    return 0;
}

void bsp_i2c_slave_copy_mem(uint8_t *dst)
{
    uint32_t primask;

    if (dst == NULL)
    {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(dst, g_slave_regs, BSP_I2C_SLAVE_MEM_SIZE);
    __set_PRIMASK(primask);
}

int bsp_i2c_slave_update_tx(const uint8_t *tx_buf, uint16_t tx_len)
{
    uint8_t tmp[BSP_I2C_SLAVE_MEM_SIZE];
    uint32_t primask;
    uint16_t i;

    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_SLAVE)
    {
        g_last_error = BSP_I2C_ERR_STATE;
        return -1;
    }
    if ((tx_buf == NULL) || (tx_len == 0U) ||
        (tx_len > BSP_I2C_SLAVE_MEM_SIZE))
    {
        g_last_error = BSP_I2C_ERR_PARAM;
        return -1;
    }
    for (i = 0U; i < tx_len; i++)
    {
        tmp[i] = tx_buf[i];
    }
    for (i = tx_len; i < BSP_I2C_SLAVE_MEM_SIZE; i++)
    {
        tmp[i] = 0xFFU;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    memcpy(g_slave_regs, tmp, BSP_I2C_SLAVE_MEM_SIZE);
    __set_PRIMASK(primask);
    g_last_error = BSP_I2C_ERR_NONE;
    return 0;
}

uint8_t bsp_i2c_slave_get_event(void)
{
    uint8_t events;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    events = g_slave_events;
    g_slave_events = 0U;
    __set_PRIMASK(primask);
    return events;
}

uint16_t bsp_i2c_slave_get_rx_count(void)
{
    return g_slave_rx_count;
}

uint16_t bsp_i2c_slave_get_tx_count(void)
{
    return g_slave_tx_count;
}

const uint8_t *bsp_i2c_slave_get_tx_data(void)
{
    return g_slave_tx_active;
}

void bsp_i2c_recover(void)
{
    if (g_initialized == 0U)
    {
        return;
    }
    /* HAL's BERR handler sets CR1.SWRST and leaves it set, which stops the
       peripheral. HAL_I2C_Init() rebuilds CR1/CR2/CCR and releases the pins. */
    (void)HAL_I2C_Init(&hi2c1);
}

/*==============================================================================
 *  HAL I2C callbacks (runtime role dispatch)
 *============================================================================*/
void HAL_I2C_AddrCallback(I2C_HandleTypeDef *hi2c, uint8_t TransferDirection,
                          uint16_t AddrMatchCode)
{
    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_SLAVE)
    {
        return;
    }
    if ((hi2c->Instance != I2C1) || (g_slave_rx == NULL))
    {
        return;
    }
    if (AddrMatchCode != (uint16_t)((uint16_t)g_own_addr7 << 1))
    {
        return;
    }

    if (TransferDirection == I2C_DIRECTION_TRANSMIT)
    {
        /* Master writes: slave receives into g_slave_rx. */
        g_slave_dir = 1U;
        g_slave_rx_count = 0U;
        g_slave_write_applied = 0U;
        g_slave_events |= BSP_I2C_EVT_ADDR_WRITE;
        if (HAL_I2C_Slave_Seq_Receive_IT(hi2c, g_slave_rx, g_slave_rx_len,
                                         I2C_FIRST_AND_LAST_FRAME) != HAL_OK)
        {
            g_slave_events |= BSP_I2C_EVT_ERROR;
        }
    }
    else
    {
        uint8_t  *tx_ptr;
        uint16_t  tx_len;

        /* Master reads. If this repeated start follows a write phase inside
           the same transfer, apply the write (pointer / register data)
           first. A plain read uses the current pointer (0 after STOP). */
        if (g_slave_dir == 1U)
        {
            uint16_t rx_count = (uint16_t)(hi2c->XferSize - hi2c->XferCount);

            if (rx_count > 0U)
            {
                g_slave_rx_count = rx_count;
                g_slave_events |= BSP_I2C_EVT_RX_DONE;
                slave_apply_write();
            }
        }

        g_slave_dir = 2U;
        g_slave_tx_count = 0U;
        g_slave_events |= BSP_I2C_EVT_ADDR_READ;
        slave_build_tx_window();
        tx_ptr = g_slave_tx_win;
        tx_len = BSP_I2C_SLAVE_MEM_SIZE;
        if (HAL_I2C_Slave_Seq_Transmit_IT(hi2c, tx_ptr, tx_len,
                                          I2C_FIRST_AND_LAST_FRAME) != HAL_OK)
        {
            g_slave_events |= BSP_I2C_EVT_ERROR;
        }
    }
}

void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_SLAVE)
    {
        return;
    }
    if (hi2c->Instance == I2C1)
    {
        g_slave_rx_count = (uint16_t)(hi2c->XferSize - hi2c->XferCount);
        g_slave_events |= BSP_I2C_EVT_RX_DONE;
        slave_apply_write();
    }
}

void HAL_I2C_SlaveTxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_SLAVE)
    {
        return;
    }
    if (hi2c->Instance == I2C1)
    {
        g_slave_tx_count = (uint16_t)(hi2c->XferSize - hi2c->XferCount);
        g_slave_events |= BSP_I2C_EVT_TX_DONE;
    }
}

void HAL_I2C_ListenCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_SLAVE)
    {
        return;
    }
    if (hi2c->Instance == I2C1)
    {
        slave_apply_write();      /* apply a write that ended with STOP */
        g_slave_dir = 0U;         /* STOP ends any combined transaction */
        g_slave_reg_ptr = 0U;     /* pointer resets to 0 on STOP */
        g_slave_write_applied = 0U;
        g_slave_events |= BSP_I2C_EVT_LISTEN;
    }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    uint32_t error_code;
    uint16_t count;

    if (g_initialized == 0U || g_role != BSP_I2C_ROLE_SLAVE)
    {
        return;
    }
    if (hi2c->Instance != I2C1)
    {
        return;
    }

    error_code = hi2c->ErrorCode;
    if ((error_code & HAL_I2C_ERROR_AF) != 0U)
    {
        /* A master STOP / NACK before the fixed buffer length is normal for
           variable-length transfers on HAL listen mode. Turn it into RX_DONE
           or TX_DONE with the actual byte count instead of an error. */
        count = (uint16_t)(hi2c->XferSize - hi2c->XferCount);
        if (g_slave_dir == 1U)
        {
            if (count > 0U)
            {
                g_slave_rx_count = count;
                g_slave_events |= BSP_I2C_EVT_RX_DONE;
                slave_apply_write();
            }
            else
            {
                g_slave_events |= BSP_I2C_EVT_LISTEN;
            }
        }
        else if (g_slave_dir == 2U)
        {
            /* One prefetched byte may still sit in DR without ever being
               clocked by the master; report only the bytes the master read. */
            g_slave_tx_count = (count > 0U) ? (uint16_t)(count - 1U) : 0U;
            g_slave_events |= BSP_I2C_EVT_TX_DONE;
        }
    }
    else if (error_code != HAL_I2C_ERROR_NONE)
    {
        g_slave_events |= BSP_I2C_EVT_ERROR;
    }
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
