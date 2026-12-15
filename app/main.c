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

#include "bsp_usb.h"
#if USB_USE_CDC
#if USB_APP_MODE == USB_APP_MODE_SPI
#include "bsp_spi.h"
#include "app_usbtospi.h"
#elif USB_APP_MODE == USB_APP_MODE_I2C
#include "bsp_i2c.h"
#include "app_usbtoi2c.h"
#else
#include "app_usbtouart.h"
#endif
#elif USB_USE_HID
#include "usbd_hid.h"
#endif

#if USB_USE_HID
/*==============================================================================
 *  Function: static void hid_queue_click(uint8_t id)
 *  brief:    Remember a button click; hid_button_task() turns it into an HID
 *            report when the IN endpoint is idle.
 *============================================================================*/
static void hid_queue_click(uint8_t id);
static void hid_button_task(void);

/* One button click at a time; the report is sent when IN is free. */
static struct
{
    uint8_t  active;
    uint8_t  press_sent;
    uint8_t  buttons;
    uint32_t release_tick;
} g_hid_click;
#endif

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
  bsp_usb_init();                        /* CDC or HID, selected by macros */
#if USB_USE_CDC
#if USB_APP_MODE == USB_APP_MODE_SPI
  bsp_spi_init();
  app_usbtospi_init();
#elif USB_APP_MODE == USB_APP_MODE_I2C
  bsp_i2c_init();
  app_usbtoi2c_init();
#else
  app_usbtouart_init();
#endif
#endif
  app_button_init();

  /* Sine demo disabled while the USB-UART bridge is being tested. Re-enable
     these three lines (and remove app_bridge_task() from the loop) to get the
     VOFA JustFloat stream back on USART1. */
#if 0
  app_sin_init();
  bsp_timer4_init();
  bsp_timer4_reg_cb(app_sin_tick_1ms);
#endif

  /* Main loop: every task is time-sliced by bsp_get_tick(). Keep it
     non-blocking, or the UART TX queue and the button scan will starve. */
  while (1)
  {
      uint8_t id, evt;
      static uint32_t button_tick_count;
      static uint32_t led_toggle_tick_count;

#if USB_USE_CDC
#if USB_APP_MODE == USB_APP_MODE_SPI
      /* USB CDC <-> SPI2 bridge between two boards. */
      app_usbtospi_task();
#elif USB_APP_MODE == USB_APP_MODE_I2C
      /* USB CDC <-> I2C1 bridge between two boards. */
      app_usbtoi2c_task();
#else
      /* USB CDC <-> USART1 transparent bridge. Never blocks. */
      app_usbtouart_task();
#endif
#elif USB_USE_HID
      /* Turn a queued button click into a mouse report. */
      hid_button_task();
#endif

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
#if USB_USE_HID
              hid_queue_click(id);
#endif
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

#if USB_USE_HID
/*==============================================================================
 *  Function: static void hid_queue_click(uint8_t id)
 *  brief:    Remember a button click. hid_button_task() turns it into a HID
 *            report when the IN endpoint is idle. Short and long press both
 *            produce one click; only one click is pending at a time.
 *============================================================================*/
static void hid_queue_click(uint8_t id)
{
  if (g_hid_click.active != 0U)
  {
      return;
  }

  g_hid_click.active = 1U;
  g_hid_click.press_sent = 0U;
  g_hid_click.buttons = (id == (uint8_t)BTN_LEFT) ? 0x01U : 0x02U;
}

/*==============================================================================
 *  Function: static void hid_button_task(void)
 *  brief:    Send the press report, hold it for 30ms, then send a release
 *            report. Called from the main loop; never blocks.
 *============================================================================*/
static void hid_button_task(void)
{
  USBD_HID_HandleTypeDef *hhid;
  uint8_t report[4] = {0U, 0U, 0U, 0U};

  if ((g_hid_click.active == 0U) ||
      (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED))
  {
      return;
  }
  if (hUsbDeviceFS.pClassData == NULL)
  {
      return;
  }

  hhid = (USBD_HID_HandleTypeDef *)hUsbDeviceFS.pClassData;
  if (hhid->state != HID_IDLE)
  {
      return;                       /* previous report still in flight */
  }

  if (g_hid_click.press_sent == 0U)
  {
      report[0] = g_hid_click.buttons;
      (void)USBD_HID_SendReport(&hUsbDeviceFS, report, 4U);
      g_hid_click.press_sent = 1U;
      g_hid_click.release_tick = bsp_get_tick() + 30U;
  }
  else if ((int32_t)(bsp_get_tick() - g_hid_click.release_tick) < 0)
  {
      return;                       /* hold the button a little longer */
  }
  else
  {
      report[0] = 0U;
      (void)USBD_HID_SendReport(&hUsbDeviceFS, report, 4U);
      g_hid_click.active = 0U;
      g_hid_click.press_sent = 0U;
  }
}
#endif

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
