/**
 ******************************************************************************
 * @file    bsp_sysclock.c
 * @brief   System clock -- init and frequency setup for the F103.
 *
 *          HSE 8 MHz -> PLL x9 -> SYSCLK = HCLK = 72 MHz
 *                                PCLK1 = 36 MHz
 *                                PCLK2 = 72 MHz
 *
 * @author  Tim
 * @date    2026-09-28
 ******************************************************************************
 */
#include "stm32f1xx_hal.h"

/*==============================================================================
 *  Function: void bsp_sysclock_init(void)
 *  brief:    Configure the oscillators and the CPU/AHB/APB bus clocks.
 *            Halts in place if either HAL call fails.
 *============================================================================*/
void bsp_sysclock_init(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* Initializes the RCC oscillators according to the specified parameters
       in the RCC_OscInitTypeDef structure. */
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        /* Error_Handler(); */
        while(1);
    }

    /* Initializes the CPU, AHB and APB bus clocks. */
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                          |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        /* Error_Handler(); */
        while(1);
    }
}

/* end of file */
