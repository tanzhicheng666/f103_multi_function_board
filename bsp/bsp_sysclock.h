/**
 ******************************************************************************
 * @file    bsp_sysclock.h
 * @brief   System clock configuration for F103 bare-metal.
 *
 *          HSE 8 MHz -> PLL x9 -> SYSCLK = HCLK = 72 MHz
 *                                PCLK1 = 36 MHz
 *                                PCLK2 = 72 MHz
 *
 * @author  Tim
 * @date    2026-09-28
 ******************************************************************************
 */
#ifndef __BSP_SYSCLOCK_H
#define __BSP_SYSCLOCK_H

#include <stdint.h>

/* ---- Clock source ---- */
#define BSP_HSE_VALUE       8000000U

/* ---- Resulting frequencies (Hz) ---- */
#define BSP_SYSCLK_HZ       72000000U
#define BSP_HCLK_HZ         72000000U
#define BSP_PCLK1_HZ        36000000U
#define BSP_PCLK2_HZ        72000000U

/* ---- API ---- */
void bsp_sysclock_init(void);

#endif /* __BSP_SYSCLOCK_H */

/* end of file */
