/**
  ******************************************************************************
  * @file    usbd_conf.c
  * @author  MCD Application Team
  * @brief   USB device low level interface for the STM32F103 USB FS core.
  *
  *          Maps the USBD_LL_* API onto the HAL PCD driver and forwards the
  *          HAL PCD callbacks into the USB Device Library.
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

/* Includes ------------------------------------------------------------------*/
#include "usbd_core.h"
#include "usbd_conf.h"

/* Private defines -----------------------------------------------------------*/
/* PMA (packet memory) layout, byte offsets inside the 512-byte PMA.
   BTABLE occupies 0x00..0x3F (8 endpoints x 8 bytes), matching the ST HAL
   examples. EP0 OUT/IN and EP1 IN are common to both classes. */
#define PMA_EP0_OUT_ADDR      0x40U
#define PMA_EP0_IN_ADDR       0x80U
#define PMA_EP1_IN_ADDR       0xC0U

#if USB_USE_CDC
/* CDC data EP1 OUT and command EP2 IN. */
#define PMA_EP2_IN_ADDR       0x100U
#define PMA_EP1_OUT_ADDR      0x110U
#endif

/* Private variables ---------------------------------------------------------*/
PCD_HandleTypeDef hpcd_USB_FS;

/*==============================================================================
 *  Function: static USBD_StatusTypeDef usbd_ll_status(HAL_StatusTypeDef)
 *  brief:    Convert a HAL status into the matching USB Device Library status.
 *============================================================================*/
static USBD_StatusTypeDef usbd_ll_status(HAL_StatusTypeDef status)
{
    if (status == HAL_OK)
    {
        return USBD_OK;
    }
    if (status == HAL_BUSY)
    {
        return USBD_BUSY;
    }
    return USBD_FAIL;
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev)
 *  brief:    Initialize the USB FS peripheral and its PMA, then link the PCD
 *            handle and the device handle to each other.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev)
{
    hpcd_USB_FS.Instance = USB;
    hpcd_USB_FS.Init.dev_endpoints = 8U;
    hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;
    hpcd_USB_FS.Init.ep0_mps = PCD_EP0MPS_64;
    hpcd_USB_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
    hpcd_USB_FS.Init.Sof_enable = DISABLE;
    hpcd_USB_FS.Init.low_power_enable = DISABLE;
    hpcd_USB_FS.Init.lpm_enable = DISABLE;
    hpcd_USB_FS.Init.battery_charging_enable = DISABLE;

    hpcd_USB_FS.pData = pdev;
    pdev->pData = &hpcd_USB_FS;

    if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK)
    {
        return USBD_FAIL;
    }

    /* The F1 core has no FIFO sizing registers: each endpoint buffer must be
       placed in PMA by hand. Missing or overlapping buffers break enumeration. */
    (void)HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x00U, PCD_SNG_BUF,
                              PMA_EP0_OUT_ADDR);
    (void)HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x80U, PCD_SNG_BUF,
                              PMA_EP0_IN_ADDR);
    (void)HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x81U, PCD_SNG_BUF,
                              PMA_EP1_IN_ADDR);
#if USB_USE_CDC
    (void)HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x82U, PCD_SNG_BUF,
                              PMA_EP2_IN_ADDR);
    (void)HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x01U, PCD_SNG_BUF,
                              PMA_EP1_OUT_ADDR);
#endif

    return USBD_OK;
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *pdev)
 *  brief:    Release the USB FS peripheral.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *pdev)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_DeInit(&hpcd_USB_FS));
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *pdev)
 *  brief:    Enable the USB peripheral and its interrupts.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *pdev)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_Start(&hpcd_USB_FS));
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *pdev)
 *  brief:    Disable the USB peripheral and its interrupts.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *pdev)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_Stop(&hpcd_USB_FS));
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_OpenEP(...)
 *  brief:    Open one endpoint with the requested type and packet size.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr,
                                  uint8_t ep_type, uint16_t ep_mps)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_EP_Open(&hpcd_USB_FS, ep_addr, ep_mps,
                                          ep_type));
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_CloseEP(...)
 *  brief:    Close one endpoint.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_EP_Close(&hpcd_USB_FS, ep_addr));
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_FlushEP(...)
 *  brief:    Flush one endpoint. The F1 core has no FIFO, so this is a no-op
 *            at the HAL level.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_EP_Flush(&hpcd_USB_FS, ep_addr));
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_StallEP(...)
 *  brief:    Set a STALL condition on one endpoint.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_EP_SetStall(&hpcd_USB_FS, ep_addr));
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_ClearStallEP(...)
 *  brief:    Clear a STALL condition on one endpoint.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *pdev,
                                        uint8_t ep_addr)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_EP_ClrStall(&hpcd_USB_FS, ep_addr));
}

/*==============================================================================
 *  Function: uint8_t USBD_LL_IsStallEP(...)
 *  brief:    Return 1 when the endpoint is currently stalled.
 *============================================================================*/
uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    (void)pdev;

    if ((ep_addr & 0x80U) != 0U)
    {
        return hpcd_USB_FS.IN_ep[ep_addr & 0x0FU].is_stall;
    }
    return hpcd_USB_FS.OUT_ep[ep_addr & 0x0FU].is_stall;
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_SetUSBAddress(...)
 *  brief:    Apply the address assigned by the host.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *pdev,
                                         uint8_t dev_addr)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_SetAddress(&hpcd_USB_FS, dev_addr));
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_Transmit(...)
 *  brief:    Start an IN transfer. The buffer must stay valid until the
 *            matching DataIn callback.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *pdev, uint8_t ep_addr,
                                    uint8_t *pbuf, uint16_t size)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_EP_Transmit(&hpcd_USB_FS, ep_addr, pbuf,
                                              size));
}

/*==============================================================================
 *  Function: USBD_StatusTypeDef USBD_LL_PrepareReceive(...)
 *  brief:    Arm an OUT endpoint for the next packet.
 *============================================================================*/
USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *pdev,
                                          uint8_t ep_addr, uint8_t *pbuf,
                                          uint16_t size)
{
    (void)pdev;
    return usbd_ll_status(HAL_PCD_EP_Receive(&hpcd_USB_FS, ep_addr, pbuf,
                                             size));
}

/*==============================================================================
 *  Function: uint32_t USBD_LL_GetRxDataSize(...)
 *  brief:    Return the number of bytes received by the last OUT transfer.
 *============================================================================*/
uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *pdev, uint8_t ep_addr)
{
    (void)pdev;
    return HAL_PCD_EP_GetRxCount(&hpcd_USB_FS, ep_addr);
}

/*==============================================================================
 *  Function: void USBD_LL_Delay(uint32_t Delay)
 *  brief:    Blocking delay used by the control request handling.
 *============================================================================*/
void USBD_LL_Delay(uint32_t Delay)
{
    HAL_Delay(Delay);
}

/*==============================================================================
 *  HAL PCD callbacks -- forward every event into the USB Device Library.
 *  USE_HAL_PCD_REGISTER_CALLBACKS is 0, so these weak functions are used.
 *============================================================================*/
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_SetupStage((USBD_HandleTypeDef *)hpcd->pData,
                       (uint8_t *)hpcd->Setup);
}

void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    USBD_LL_DataOutStage((USBD_HandleTypeDef *)hpcd->pData, epnum,
                         hpcd->OUT_ep[epnum].xfer_buff);
}

void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    USBD_LL_DataInStage((USBD_HandleTypeDef *)hpcd->pData, epnum,
                        hpcd->IN_ep[epnum].xfer_buff);
}

void HAL_PCD_SOFCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_SOF((USBD_HandleTypeDef *)hpcd->pData);
}

void HAL_PCD_ResetCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_SetSpeed((USBD_HandleTypeDef *)hpcd->pData, USBD_SPEED_FULL);
    USBD_LL_Reset((USBD_HandleTypeDef *)hpcd->pData);
}

void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_Suspend((USBD_HandleTypeDef *)hpcd->pData);
}

void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_Resume((USBD_HandleTypeDef *)hpcd->pData);
}

void HAL_PCD_ISOOUTIncompleteCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    USBD_LL_IsoOUTIncomplete((USBD_HandleTypeDef *)hpcd->pData, epnum);
}

void HAL_PCD_ISOINIncompleteCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    USBD_LL_IsoINIncomplete((USBD_HandleTypeDef *)hpcd->pData, epnum);
}

void HAL_PCD_ConnectCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_DevConnected((USBD_HandleTypeDef *)hpcd->pData);
}

void HAL_PCD_DisconnectCallback(PCD_HandleTypeDef *hpcd)
{
    USBD_LL_DevDisconnected((USBD_HandleTypeDef *)hpcd->pData);
}

/* end of file */
