/**
 ******************************************************************************
 * @file    bsp_timer.h
 * @brief   F103 TIM4 -- 1ms periodic interrupt, the common timebase for slow
 *          tasks.
 *
 *          Why use another timer instead of SysTick:
 *            SysTick is owned by the HAL (HAL_IncTick / HAL_Delay both use it)
 *            and runs at the highest priority. Putting application code in it
 *            mixes the HAL timebase with application logic, and calling
 *            HAL_Delay from an interrupt would spin forever. TIM4 is a clean,
 *            dedicated timebase.
 *
 *          Clock: TIM4 is on APB1. The F1 rule is: when the APB prescaler is 1
 *          the timer clock equals PCLK, otherwise 2 x PCLK. This file derives
 *          the prescaler from the actual bus frequency at runtime, so changing
 *          the clock tree later won't break it.
 *
 *          WARNING: stm32f1xx_it.c must contain TIM4_IRQHandler calling
 *            HAL_TIM_IRQHandler(), otherwise the interrupt jumps into
 *            Default_Handler and hangs forever as soon as it is enabled.
 *
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#ifndef __BSP_TIMER_H
#define __BSP_TIMER_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

/* ---- Interrupt period (ms) ---- */
#define BSP_TIM4_PERIOD_MS   1U

/* ---- Interrupt priority ----
       Higher than the UART (15): the timebase must not be slowed by printing;
       Lower than SysTick (0): don't compete with the HAL timebase. */
#define BSP_TIM4_IRQ_PRIO    2U

/* ---- Periodic callback: interrupt context. Only set flags / enqueue, no
        blocking, no HAL_Delay ---- */
typedef void (*bsp_timer_cb_t)(void);

/* ---- Init: configure, enable the interrupt, and start running right away ---- */
void bsp_timer4_init(void);

/* ---- Pause / resume the timebase. Stop the timebase before Flash
        erase/write and similar operations ----
        (instruction fetch stalls during Flash access; failing to fetch the
        interrupt vector causes a HardFault) */
void bsp_timer4_stop(void);
void bsp_timer4_start(void);

/* ---- Register the periodic callback; pass NULL to unregister. Called in
        registration order in the interrupt; only one is kept ---- */
void bsp_timer4_reg_cb(bsp_timer_cb_t cb);

/* ---- Handle: used by TIM4_IRQHandler in stm32f1xx_it.c ---- */
extern TIM_HandleTypeDef htim4;

#endif /* __BSP_TIMER_H */

/* end of file */
