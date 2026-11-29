/**
  ******************************************************************************
  * @file    usbd_cdc_if.h
  * @author  MCD Application Team
  * @brief   Header for the CDC media access layer.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2015 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                      www.st.com/SLA0044
  *
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USBD_CDC_IF_H
#define __USBD_CDC_IF_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "usbd_cdc.h"

/* Exported types ------------------------------------------------------------*/
/* Exported constants --------------------------------------------------------*/

/* Interface callbacks registered with USBD_CDC_RegisterInterface(). */
extern USBD_CDC_ItfTypeDef USBD_CDC_fops;

/* Exported functions --------------------------------------------------------*/

/* Non-blocking byte pipe. CDC_Write() copies into a TX ring, CDC_Flush()
   moves one 64-byte packet to the USB core and must be polled from the main
   loop. CDC_Read() drains the RX ring filled by the USB interrupt. */
uint16_t CDC_Write(const uint8_t *buf, uint16_t len);
uint16_t CDC_Read(uint8_t *buf, uint16_t len);
uint16_t CDC_RxAvailable(void);
uint16_t CDC_TxFree(void);
void     CDC_Flush(void);

/* Re-arm the OUT endpoint after CDC_Receive() paused it because the RX ring
   was nearly full. Call it from the main loop after draining the ring. */
void     CDC_RxResume(void);

/* Take a pending SET_LINE_CODING. Returns 1 and fills *out when the host has
   changed the line coding since the last call. Call from the main loop; the
   USB ISR only stores the request and sets the flag. */
uint8_t  CDC_TakeLineCodingChange(USBD_CDC_LineCodingTypeDef *out);

#ifdef __cplusplus
}
#endif

#endif /* __USBD_CDC_IF_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
