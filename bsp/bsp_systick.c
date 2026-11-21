/**
 ******************************************************************************
 * @file    bsp_systick.c
 * @brief   F103 SysTick -- 1ms HAL timebase access.
 *
 *          SysTick is owned by the HAL; HAL_IncTick() increments the tick
 *          counter inside SysTick_Handler. This file only configures the
 *          period and exposes the counter read.
 *
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#include "bsp_systick.h"
#include "stm32f1xx_hal.h"

/*==============================================================================
 *  Function: void bsp_systick_init(void)
 *  brief:    Set SysTick to a 1ms period at the current HCLK and give it the
 *            highest interrupt priority.
 *============================================================================*/
void bsp_systick_init(void)
{
    HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq()/1000);
    HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
}

/*==============================================================================
 *  Function: uint32_t bsp_get_tick(void)
 *  Return:   milliseconds since startup
 *============================================================================*/
uint32_t bsp_get_tick(void)
{
    return HAL_GetTick();
}

/* end of file */
