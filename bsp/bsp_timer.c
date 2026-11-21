/**
 ******************************************************************************
 * @file    bsp_timer.c
 * @brief   F103 TIM4 -- 1ms periodic interrupt.
 *
 *          Divider math: scale the counter down to 1MHz, then set
 *          ARR = 1000 - 1, so it overflows every 1000 counts = 1ms. The two
 *          steps are computed separately, so changing the period to 5ms or
 *          500us later only requires touching BSP_TIM4_PERIOD_MS.
 *
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#include "bsp_timer.h"


/*==============================================================================
 * Handle -- used by stm32f1xx_it.c
 *============================================================================*/
TIM_HandleTypeDef htim4;

static bsp_timer_cb_t s_cb;

/* Counter frequency: divide down to this first, then set the period with ARR */
#define TIM4_TICK_HZ   1000000U

/* ARR: 1MHz / 1000 = 1kHz -> 1ms. Changing BSP_TIM4_PERIOD_MS scales it proportionally */
#define TIM4_ARR_VAL   ((TIM4_TICK_HZ / 1000U) * BSP_TIM4_PERIOD_MS - 1U)

/*==============================================================================
 *  Function: void bsp_timer4_init(void)
 *============================================================================*/
void bsp_timer4_init(void)
{
    uint32_t pclk1;
    uint32_t timclk;
    uint32_t psc;

    s_cb = (bsp_timer_cb_t)0;

    __HAL_RCC_TIM4_CLK_ENABLE();

    /* When APB1 prescaler = 1 the timer clock = PCLK1, otherwise = 2 x PCLK1
       (the F1 multiplier rule). Don't hard-code 72MHz -- if APB1 is ever set to
       DIV1, a hard-coded value doubles the period, and the symptom ("the timer
       runs twice as slow") is hard to trace back to the clock tree. */
    pclk1  = HAL_RCC_GetPCLK1Freq();
    timclk = (pclk1 == HAL_RCC_GetHCLKFreq()) ? pclk1 : (pclk1 * 2U);

    psc = timclk / TIM4_TICK_HZ;
    if (psc == 0U) {
        psc = 1U;                             /* fallback below 1MHz, avoid -1 underflow */
    }

    htim4.Instance               = TIM4;
    htim4.Init.Prescaler         = psc - 1U;
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = TIM4_ARR_VAL;
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;  /* period change takes effect immediately */

    if (HAL_TIM_Base_Init(&htim4) != HAL_OK) {
        while (1) { }                         /* init failed, halt here */
    }

    HAL_NVIC_SetPriority(TIM4_IRQn, BSP_TIM4_IRQ_PRIO, 0);
    HAL_NVIC_EnableIRQ(TIM4_IRQn);

    bsp_timer4_start();
}

/*==============================================================================
 *  Function: void bsp_timer4_start(void) / bsp_timer4_stop(void)
 *============================================================================*/
void bsp_timer4_start(void)
{
    (void)HAL_TIM_Base_Start_IT(&htim4);
}

void bsp_timer4_stop(void)
{
    (void)HAL_TIM_Base_Stop_IT(&htim4);
}

/*==============================================================================
 *  Function: void bsp_timer4_reg_cb(bsp_timer_cb_t cb)
 *============================================================================*/
void bsp_timer4_reg_cb(bsp_timer_cb_t cb)
{
    s_cb = cb;
}

/*==============================================================================
 *  Period elapsed -- interrupt context
 *
 *  If TIM1 is later used for PWM and also enables the update interrupt, it
 *  shares this one callback, so check Instance first before doing anything.
 *============================================================================*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM4) {
        if (s_cb != (bsp_timer_cb_t)0) {
            s_cb();
        }
    }
}

/* end of file */
