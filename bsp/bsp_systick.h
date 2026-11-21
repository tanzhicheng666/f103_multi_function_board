/**
 ******************************************************************************
 * @file    bsp_systick.h
 * @brief   F103 SysTick -- 1ms HAL timebase access.
 *
 *          bsp_systick_init() sets SysTick to 1ms. bsp_get_tick() returns the
 *          HAL tick counter, i.e. milliseconds since startup.
 *
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#ifndef __BSP_SYSTICK_H
#define __BSP_SYSTICK_H

#include <stdint.h>

/* ---- API ---- */
void bsp_systick_init(void);
uint32_t bsp_get_tick(void);

#endif /* __BSP_SYSTICK_H */

/* end of file */
