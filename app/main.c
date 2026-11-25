/**
 ******************************************************************************
 * @file    main.c
 * @brief   Application entry point.
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#include "main.h"
#include <stdio.h>

#include "usbd_core.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "usbd_desc.h"

/* USB device handle -- used by the CDC interface layer and the main loop. */
USBD_HandleTypeDef hUsbDeviceFS;

/*==============================================================================
 *  Function: static void usb_cdc_init(void)
 *  brief:    Bring up the USB FS device as a CDC virtual COM port.
 *============================================================================*/
static void usb_cdc_init(void);

/*==============================================================================
 *  Function: int main(void)
 *  brief:    Initialize the board and run the main polling loop.
 *  Return:   never returns
 *============================================================================*/
int main(void)
{
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Initialize all configured peripherals.
     Order matters: the system clock must be set before any peripheral is
     configured, and app_button_init() assumes GPIO has already been set up. */
  bsp_sysclock_init();
  bsp_gpio_init();
  bsp_uart_init();
  usb_cdc_init();                        /* enumerates as a virtual COM port */
  app_button_init();

  /* Sine demo: TIM4 produces a 1ms tick, one JustFloat frame per tick.
     app_sin_init() first, then register the callback -- bsp_timer4_init()
     clears the callback slot, so registering before it would be lost. */
  app_sin_init();
  bsp_timer4_init();                     /* 1ms timebase, starts running after init */
  bsp_timer4_reg_cb(app_sin_tick_1ms);   /* WARNING: register after init, or init clears it */

  /* Main loop: every task is time-sliced by bsp_get_tick(). Keep it
     non-blocking, or the UART TX queue and the button scan will starve. */
  while (1)
  {
      uint8_t id, evt;
      uint16_t cdc_len;
      static uint8_t cdc_buf[64];
      static uint32_t button_tick_count;
      static uint32_t led_toggle_tick_count;

      /* USB CDC echo: drain the RX ring, queue the bytes back, then let the
         USB core send at most one packet. All three calls are non-blocking. */
      cdc_len = CDC_Read(cdc_buf, (uint16_t)sizeof(cdc_buf));
      if (cdc_len > 0U)
      {
          (void)CDC_Write(cdc_buf, cdc_len);
      }
      CDC_Flush();

      /* Button scan every 20ms (20 x 1ms tick). */
      if(bsp_get_tick() - button_tick_count >= 20)
      {
          button_tick_count = bsp_get_tick();
          app_button_scan();
      }

      /* Heartbeat LED: toggle every 500ms. */
      if(bsp_get_tick() - led_toggle_tick_count >= 500)
      {
          led_toggle_tick_count = bsp_get_tick();
          bsp_led_run_toggle();
      }

      /* Drain all pending button events; every short or long press toggles
         the debug LED. */
      while (app_button_fetch(&id, &evt))
      {
          if (evt == BTN_EVT_SHORT || evt == BTN_EVT_LONG)
          {
              bsp_led_debug_toggle();
              /* WARNING: disabled for now: printf and the sine wave's JustFloat
                 share the same UART. ASCII bytes inserted into the float stream
                 break VOFA's frame alignment and the waveform turns into a mess
                 of scrambled lines. To debug buttons, unregister app_sin first. */
              /* printf("Button %d event: %s\r\n", id,
                        (evt == BTN_EVT_SHORT) ? "SHORT" : "LONG"); */
          }
      }
  }
}

/*==============================================================================
 *  Function: static void usb_cdc_init(void)
 *  brief:    Initialize the device, attach the CDC class and start the core.
 *            The device becomes visible to the host only after USBD_Start().
 *============================================================================*/
static void usb_cdc_init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* The board's D+ 1.5k pull-up is hard-wired, so an MCU reset alone does
     not make the host see a disconnect. Pull D+ low for 50ms to force one,
     then release it; HAL_PCD_MspInit puts PA12 back into USB AF mode and
     the pull-up creates a fresh connect. */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  gpio.Pin = GPIO_PIN_12;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &gpio);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_12, GPIO_PIN_RESET);
  HAL_Delay(50);
  HAL_GPIO_DeInit(GPIOA, GPIO_PIN_12);

  if (USBD_Init(&hUsbDeviceFS, &CDC_Desc, 0U) != USBD_OK)
  {
      Error_Handler();
  }
  if (USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC) != USBD_OK)
  {
      Error_Handler();
  }
  if (USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_CDC_fops) != USBD_OK)
  {
      Error_Handler();
  }
  if (USBD_Start(&hUsbDeviceFS) != USBD_OK)
  {
      Error_Handler();
  }
}

/*==============================================================================
 *  Function: void Error_Handler(void)
 *  brief:    Fatal error trap. Disables interrupts and spins forever, so the
 *            debugger can catch the CPU here.
 *============================================================================*/
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/*==============================================================================
 *  Function: void assert_failed(uint8_t *file, uint32_t line)
 *  brief:    Called when assert_param() fails. Report the file and line here,
 *            e.g. over the UART, then halt.
 *============================================================================*/
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/* end of file */
