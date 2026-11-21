/**
 ******************************************************************************
 * @file    bsp_gpio.c
 * @brief   F103 GPIO -- run/debug LEDs and user buttons.
 *
 *          LED output is push-pull, active low.
 *          Buttons are inputs with external pull-ups, active low; the read
 *          functions normalize the polarity to 1 = pressed.
 *
 * @author  Tim
 * @date    2026-11-21
 ******************************************************************************
 */
#include "bsp_gpio.h"

/*==============================================================================
 *  Function: void bsp_gpio_init(void)
 *  brief:    Configure the LED outputs and button inputs.
 *
 *            PB4 is JTAG's NJTRST after reset; it must be released before use
 *            as a normal IO. NOJTAG keeps SWD on PA13/PA14, so download/debug
 *            still works.
 *============================================================================*/
void bsp_gpio_init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_AFIO_REMAP_SWJ_NOJTAG();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pin = LED_RUN_PIN | LED_DEBUG_PIN;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(LED_RUN_PORT, &GPIO_InitStruct);
    HAL_GPIO_WritePin(LED_RUN_PORT, LED_RUN_PIN | LED_DEBUG_PIN, GPIO_PIN_SET);

    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pin = BUTTON_LEFT_PIN | BUTTON_RIGHT_PIN;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BUTTON_LEFT_PORT, &GPIO_InitStruct);
}

/*==============================================================================
 *  Function: void bsp_led_run_on/off/toggle(void)
 *  brief:    Run LED control. Active low: on = reset, off = set.
 *============================================================================*/
void bsp_led_run_on(void)
{
    HAL_GPIO_WritePin(LED_RUN_PORT, LED_RUN_PIN, GPIO_PIN_RESET);
}

void bsp_led_run_off(void)
{
    HAL_GPIO_WritePin(LED_RUN_PORT, LED_RUN_PIN, GPIO_PIN_SET);
}

void bsp_led_run_toggle(void)
{
    HAL_GPIO_TogglePin(LED_RUN_PORT, LED_RUN_PIN);
}

/*==============================================================================
 *  Function: void bsp_led_debug_on/off/toggle(void)
 *  brief:    Debug LED control. Active low: on = reset, off = set.
 *============================================================================*/
void bsp_led_debug_on(void)
{
    HAL_GPIO_WritePin(LED_DEBUG_PORT, LED_DEBUG_PIN, GPIO_PIN_RESET);
}

void bsp_led_debug_off(void)
{
    HAL_GPIO_WritePin(LED_DEBUG_PORT, LED_DEBUG_PIN, GPIO_PIN_SET);
}

void bsp_led_debug_toggle(void)
{
    HAL_GPIO_TogglePin(LED_DEBUG_PORT, LED_DEBUG_PIN);
}

/*==============================================================================
 *  Function: uint8_t bsp_button_left_read(void) / bsp_button_right_read(void)
 *  Return:   1 = pressed, 0 = released
 *  brief:    Buttons are externally pulled up: pressed = low level, normalized
 *            here to 1 = pressed.
 *============================================================================*/
uint8_t bsp_button_left_read(void)
{
    return (HAL_GPIO_ReadPin(BUTTON_LEFT_PORT, BUTTON_LEFT_PIN) == GPIO_PIN_RESET) ? 1U : 0U;
}

uint8_t bsp_button_right_read(void)
{
    return (HAL_GPIO_ReadPin(BUTTON_RIGHT_PORT, BUTTON_RIGHT_PIN) == GPIO_PIN_RESET) ? 1U : 0U;
}

/* end of file */
