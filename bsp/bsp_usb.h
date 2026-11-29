/**
 ******************************************************************************
 * @file    bsp_usb.h
 * @brief   USB device board support: peripheral init, class selection and
 *          the low-level PCD adapter.
 *
 *          The class is selected by USB_USE_CDC / USB_USE_HID in usbd_conf.h.
 *          Application code talks to the class-specific interface
 *          (usbd_cdc_if.h or usbd_hid.h), not to this layer directly.
 *
 * @author  Tim
 * @date    2026-11-29
 ******************************************************************************
 */
#ifndef __BSP_USB_H
#define __BSP_USB_H

#include "stm32f1xx_hal.h"
#include "usbd_def.h"

/* Device handle -- referenced by the class interface files and the HID
   application code. */
extern USBD_HandleTypeDef hUsbDeviceFS;

/* PCD handle -- referenced by the USB low-priority interrupt handler. */
extern PCD_HandleTypeDef hpcd_USB_FS;

/* ---- Init: soft disconnect, USBD init, class registration, USBD_Start.
        Call once after the system clock is running. ---- */
void bsp_usb_init(void);

#endif /* __BSP_USB_H */

/* end of file */
