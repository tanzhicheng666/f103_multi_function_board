/**
 ******************************************************************************
 * @file    main.c
 * @brief   Application entry point.
 *
 *          USB CDC runs the MFB Studio command protocol (app_mfb). The active
 *          function (UART bridge / I2C debug / SPI) is selected at runtime by
 *          the host, so one firmware image serves all functions.
 *
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#include "main.h"
#include <stdio.h>

#include "bsp_usb.h"
#include "bsp_systick.h"
#include "app_mfb.h"

/*==============================================================================
 *  Function: int main(void)
 *  brief:    Initialize the board and run the main polling loop.
 *  Return:   never returns
 *============================================================================*/
int main(void)
{
  /* Reset all peripherals, initializes Flash interface and SysTick. */
  HAL_Init();

  /* Initialize all configured peripherals. Order matters: the system clock
     must be set before any peripheral is configured. */
  bsp_sysclock_init();
  bsp_gpio_init();
  bsp_uart_init();
  bsp_usb_init();
  app_mfb_init();
  app_button_init();

  /* Main loop: every task is time-sliced by bsp_get_tick(). Keep it
     non-blocking so the USB protocol, UART TX queue and button scan do not
     starve each other. */
  while (1)
  {
      uint8_t id, evt;
      static uint32_t button_tick_count;
      static uint32_t led_toggle_tick_count;

      app_mfb_task();

      /* Button scan every 20ms (20 x 1ms tick). */
      if ((uint32_t)(bsp_get_tick() - button_tick_count) >= 20U)
      {
          button_tick_count = bsp_get_tick();
          app_button_scan();
      }

      /* Heartbeat LED: toggle every 500ms. */
      if ((uint32_t)(bsp_get_tick() - led_toggle_tick_count) >= 500U)
      {
          led_toggle_tick_count = bsp_get_tick();
          bsp_led_run_toggle();
      }

      /* Drain all pending button events; every short or long press toggles
         the debug LED. */
      while (app_button_fetch(&id, &evt))
      {
          if ((evt == BTN_EVT_SHORT) || (evt == BTN_EVT_LONG))
          {
              bsp_led_debug_toggle();
          }
      }
  }
}

/*==============================================================================
 *  Function: void Error_Handler(void)
 *  brief:    Fatal error trap. Disables interrupts and spins forever, so the
 *            debugger can catch the CPU here.
 *============================================================================*/
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef USE_FULL_ASSERT
/*==============================================================================
 *  Function: void assert_failed(uint8_t *file, uint32_t line)
 *  brief:    Called when assert_param() fails.
 *============================================================================*/
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif /* USE_FULL_ASSERT */

/* end of file */
