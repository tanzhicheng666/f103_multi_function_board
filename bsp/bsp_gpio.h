/**
 ******************************************************************************
 * @file    bsp_gpio.h
 * @brief   F103 GPIO -- run/debug LEDs and user buttons.
 *
 *          LED_RUN / LED_DEBUG are on GPIOC, active low.
 *          BUTTON_LEFT / BUTTON_RIGHT are on PB4 / PB5, externally pulled up,
 *          pressed = low level (normalized in bsp_gpio.c).
 *
 * @author  Tim
 * @date    2026-11-21
 ******************************************************************************
 */
#ifndef __BSP_GPIO_H
#define __BSP_GPIO_H

#include "stm32f1xx_hal.h"

/* ---- Pin mapping ---- */
#define LED_RUN_PORT GPIOC
#define LED_DEBUG_PORT GPIOC
#define LED_RUN_PIN GPIO_PIN_14
#define LED_DEBUG_PIN GPIO_PIN_13

#define BUTTON_LEFT_PORT  GPIOB
#define BUTTON_RIGHT_PORT GPIOB
#define BUTTON_LEFT_PIN   GPIO_PIN_4
#define BUTTON_RIGHT_PIN  GPIO_PIN_5

/* ---- API ---- */
void bsp_gpio_init(void);
void bsp_led_run_on(void);
void bsp_led_run_off(void);
void bsp_led_run_toggle(void);
void bsp_led_debug_on(void);
void bsp_led_debug_off(void);
void bsp_led_debug_toggle(void);

/* Button read: returns 1 = pressed, 0 = released.
   The active-low polarity (external pull-up, pressed = low) is normalized
   in bsp_gpio.c, so callers don't need to care. */
uint8_t bsp_button_left_read(void);
uint8_t bsp_button_right_read(void);

#endif /* __BSP_GPIO_H */

/* end of file */
