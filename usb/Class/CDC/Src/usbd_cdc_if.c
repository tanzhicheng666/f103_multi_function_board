/**
  ******************************************************************************
  * @file    usbd_cdc_if.c
  * @author  MCD Application Team
  * @brief   CDC media access layer: a non-blocking byte pipe over USB.
  *
  *          RX runs from the USB interrupt: the callback copies the packet
  *          into a ring buffer and re-arms the OUT endpoint. The main loop
  *          drains that ring with CDC_Read().
  *
  *          TX is polled from the main loop: CDC_Write() queues bytes and
  *          CDC_Flush() hands one 64-byte packet at a time to the USB core.
  *          Only one packet may be in flight, so the staging buffer cannot be
  *          refilled until the previous transfer has completed.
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
#include "usbd_cdc_if.h"

/* Private define ------------------------------------------------------------*/
#define CDC_RX_BUF_SIZE        512U
#define CDC_TX_BUF_SIZE        512U
#define CDC_RX_PACKET_SIZE     64U
#define CDC_TX_STAGE_SIZE      64U

#define CDC_RX_BUF_MASK        (CDC_RX_BUF_SIZE - 1U)
#define CDC_TX_BUF_MASK        (CDC_TX_BUF_SIZE - 1U)

/* Private variables ---------------------------------------------------------*/
extern USBD_HandleTypeDef hUsbDeviceFS;

/* Landing buffer for the OUT endpoint. The class library does not set its own
   RxBuffer, so CDC_Init() must hand it one before the endpoint is armed. */
static uint8_t           g_rx_packet[CDC_RX_PACKET_SIZE];

/* RX ring: the USB ISR writes tail, the main loop reads head. */
static uint8_t           g_rx_buf[CDC_RX_BUF_SIZE];
static volatile uint16_t g_rx_head;
static volatile uint16_t g_rx_tail;

/* 1 = OUT endpoint not re-armed because the RX ring is nearly full. The host
   then sees NAK and throttles instead of the ring wrapping and losing data. */
static volatile uint8_t  g_rx_paused;

/* TX ring: main loop only. The staging buffer is what the USB core reads. */
static uint8_t           g_tx_buf[CDC_TX_BUF_SIZE];
static uint16_t          g_tx_head;
static uint16_t          g_tx_tail;
static uint8_t           g_tx_stage[CDC_TX_STAGE_SIZE];

static USBD_CDC_LineCodingTypeDef g_line_coding =
{
    115200U,    /* baud rate */
    0x00U,      /* one stop bit */
    0x00U,      /* no parity */
    0x08U       /* 8 data bits */
};

/* Set by the USB ISR on SET_LINE_CODING; consumed by the main loop so the
   UART can be reconfigured outside interrupt context. */
static volatile uint8_t g_line_coding_changed;

/* Private function prototypes -----------------------------------------------*/
static int8_t CDC_Init(void);
static int8_t CDC_DeInit(void);
static int8_t CDC_Control(uint8_t cmd, uint8_t *pbuf, uint16_t length);
static int8_t CDC_Receive(uint8_t *pbuf, uint32_t *Len);

/*==============================================================================
 *  Interface callback table. Registered from main via
 *  USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_CDC_fops).
 *============================================================================*/
USBD_CDC_ItfTypeDef USBD_CDC_fops =
{
    CDC_Init,
    CDC_DeInit,
    CDC_Control,
    CDC_Receive
};

/*==============================================================================
 *  Function: static uint8_t cdc_tx_idle(void)
 *  brief:    1 when the CDC class has no IN transfer in flight. The class
 *            clears TxState from its DataIn callback (interrupt context).
 *============================================================================*/
static uint8_t cdc_tx_idle(void)
{
    USBD_CDC_HandleTypeDef *hcdc;

    hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    if (hcdc == NULL)
    {
        return 0U;
    }
    return (hcdc->TxState == 0U) ? 1U : 0U;
}

/*==============================================================================
 *  Function: static uint16_t cdc_rx_free(void)
 *  brief:    Free slots in the RX ring (one slot is always kept free).
 *============================================================================*/
static uint16_t cdc_rx_free(void)
{
    return (uint16_t)((CDC_RX_BUF_SIZE - 1U)
                      - ((g_rx_tail - g_rx_head) & CDC_RX_BUF_MASK));
}

/*==============================================================================
 *  Function: static int8_t CDC_Init(void)
 *  brief:    Reset both rings when the host selects the configuration.
 *============================================================================*/
static int8_t CDC_Init(void)
{
    g_rx_head = 0U;
    g_rx_tail = 0U;
    g_tx_head = 0U;
    g_tx_tail = 0U;
    g_rx_paused = 0U;
    g_line_coding_changed = 0U;

    /* The class calls USBD_LL_PrepareReceive() with hcdc->RxBuffer right after
       this callback, so the pointer must be valid now. */
    (void)USBD_CDC_SetRxBuffer(&hUsbDeviceFS, g_rx_packet);

    return (int8_t)USBD_OK;
}

/*==============================================================================
 *  Function: static int8_t CDC_DeInit(void)
 *  brief:    Reset the pipe state when the host deselects the configuration
 *            or the bus is reset.
 *============================================================================*/
static int8_t CDC_DeInit(void)
{
    g_rx_head = 0U;
    g_rx_tail = 0U;
    g_tx_head = 0U;
    g_tx_tail = 0U;
    g_rx_paused = 0U;
    g_line_coding_changed = 0U;

    return (int8_t)USBD_OK;
}

/*==============================================================================
 *  Function: static int8_t CDC_Control(uint8_t cmd, uint8_t *pbuf, uint16_t len)
 *  brief:    Handle CDC class requests. Called from the USB interrupt; keep it
 *            short.
 *============================================================================*/
static int8_t CDC_Control(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
    switch (cmd)
    {
        case CDC_SET_LINE_CODING:
            if ((pbuf != NULL) && (length >= 7U))
            {
                g_line_coding.bitrate = (uint32_t)pbuf[0]
                                      | ((uint32_t)pbuf[1] << 8U)
                                      | ((uint32_t)pbuf[2] << 16U)
                                      | ((uint32_t)pbuf[3] << 24U);
                g_line_coding.format     = pbuf[4];
                g_line_coding.paritytype = pbuf[5];
                g_line_coding.datatype   = pbuf[6];
                g_line_coding_changed    = 1U;
            }
            break;

        case CDC_GET_LINE_CODING:
            if ((pbuf != NULL) && (length >= 7U))
            {
                pbuf[0] = (uint8_t)(g_line_coding.bitrate);
                pbuf[1] = (uint8_t)(g_line_coding.bitrate >> 8U);
                pbuf[2] = (uint8_t)(g_line_coding.bitrate >> 16U);
                pbuf[3] = (uint8_t)(g_line_coding.bitrate >> 24U);
                pbuf[4] = g_line_coding.format;
                pbuf[5] = g_line_coding.paritytype;
                pbuf[6] = g_line_coding.datatype;
            }
            break;

        case CDC_SET_CONTROL_LINE_STATE:
            /* No data stage; wValue in the setup packet would carry DTR/RTS.
               The echo pipe does not need the modem control lines. */
            break;

        case CDC_SEND_BREAK:
        default:
            break;
    }

    return (int8_t)USBD_OK;
}

/*==============================================================================
 *  Function: static int8_t CDC_Receive(uint8_t *pbuf, uint32_t *Len)
 *  brief:    USB interrupt context. Copy the OUT packet into the RX ring.
 *            Re-arm only while at least one packet of room remains; otherwise
 *            leave the endpoint NAKed and let CDC_RxResume() re-arm it later.
 *============================================================================*/
static int8_t CDC_Receive(uint8_t *pbuf, uint32_t *Len)
{
    uint32_t i;

    if ((pbuf != NULL) && (Len != NULL))
    {
        for (i = 0U; i < *Len; i++)
        {
            uint16_t next = (uint16_t)((g_rx_tail + 1U) & CDC_RX_BUF_MASK);

            if (next == g_rx_head)
            {
                break;
            }
            g_rx_buf[g_rx_tail] = pbuf[i];
            g_rx_tail = next;
        }
    }

    /* This library version does not re-arm OUT automatically after DataOut.
       Pause when less than two packets of room is left: the host gets NAK and
       the application writing to the COM port is throttled, not overrun. */
    if ((g_rx_paused == 0U) &&
        (cdc_rx_free() >= (2U * CDC_RX_PACKET_SIZE)))
    {
        if (USBD_CDC_ReceivePacket(&hUsbDeviceFS) != USBD_OK)
        {
            return (int8_t)USBD_FAIL;
        }
    }
    else
    {
        g_rx_paused = 1U;
    }

    return (int8_t)USBD_OK;
}

/*==============================================================================
 *  Function: uint16_t CDC_Write(const uint8_t *buf, uint16_t len)
 *  brief:    Queue bytes for transmission. Non-blocking.
 *  Return:   Number of bytes actually queued (less than len when full).
 *============================================================================*/
uint16_t CDC_Write(const uint8_t *buf, uint16_t len)
{
    uint16_t queued = 0U;

    if (buf == NULL)
    {
        return 0U;
    }

    while (queued < len)
    {
        uint16_t next = (uint16_t)((g_tx_tail + 1U) & CDC_TX_BUF_MASK);

        if (next == g_tx_head)
        {
            break;
        }
        g_tx_buf[g_tx_tail] = buf[queued];
        g_tx_tail = next;
        queued++;
    }

    return queued;
}

/*==============================================================================
 *  Function: uint16_t CDC_Read(uint8_t *buf, uint16_t len)
 *  brief:    Drain up to len bytes from the RX ring.
 *  Return:   Number of bytes copied.
 *============================================================================*/
uint16_t CDC_Read(uint8_t *buf, uint16_t len)
{
    uint16_t count = 0U;

    if (buf == NULL)
    {
        return 0U;
    }

    while ((count < len) && (g_rx_head != g_rx_tail))
    {
        buf[count] = g_rx_buf[g_rx_head];
        g_rx_head = (uint16_t)((g_rx_head + 1U) & CDC_RX_BUF_MASK);
        count++;
    }

    return count;
}

/*==============================================================================
 *  Function: uint16_t CDC_RxAvailable(void)
 *  brief:    Number of bytes waiting in the RX ring.
 *============================================================================*/
uint16_t CDC_RxAvailable(void)
{
    return (uint16_t)((g_rx_tail - g_rx_head) & CDC_RX_BUF_MASK);
}

/*==============================================================================
 *  Function: uint16_t CDC_TxFree(void)
 *  brief:    Free slots in the TX ring. Use it to decide how many bytes the
 *            producer may hand to CDC_Write() without being dropped.
 *============================================================================*/
uint16_t CDC_TxFree(void)
{
    return (uint16_t)((CDC_TX_BUF_SIZE - 1U)
                      - ((g_tx_tail - g_tx_head) & CDC_TX_BUF_MASK));
}

/*==============================================================================
 *  Function: void CDC_RxResume(void)
 *  brief:    Re-arm the OUT endpoint after CDC_Receive() paused it. Called
 *            from the main loop once the RX ring has been drained.
 *============================================================================*/
void CDC_RxResume(void)
{
    uint32_t primask;

    if ((g_rx_paused == 0U) ||
        (cdc_rx_free() < (2U * CDC_RX_PACKET_SIZE)))
    {
        return;
    }

    /* The USB ISR may be updating tail while we re-arm; keep it atomic. */
    primask = __get_PRIMASK();
    __disable_irq();
    if ((g_rx_paused != 0U) &&
        (cdc_rx_free() >= (2U * CDC_RX_PACKET_SIZE)))
    {
        g_rx_paused = 0U;
        (void)USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    }
    __set_PRIMASK(primask);
}

/*==============================================================================
 *  Function: uint8_t CDC_TakeLineCodingChange(USBD_CDC_LineCodingTypeDef *out)
 *  brief:    Copy out a line coding that the host changed and clear the flag.
 *            The USB ISR writes g_line_coding; disable interrupts around the
 *            copy so it cannot change halfway through.
 *  Return:   1 = *out was filled, 0 = no pending change.
 *============================================================================*/
uint8_t CDC_TakeLineCodingChange(USBD_CDC_LineCodingTypeDef *out)
{
    uint32_t primask;
    uint8_t changed = 0U;

    if (out == NULL)
    {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (g_line_coding_changed != 0U)
    {
        *out = g_line_coding;
        g_line_coding_changed = 0U;
        changed = 1U;
    }
    __set_PRIMASK(primask);

    return changed;
}

/*==============================================================================
 *  Function: void CDC_Flush(void)
 *  brief:    Move one packet from the TX ring to the USB core. Call it from
 *            the main loop; it returns immediately while a transfer is busy.
 *============================================================================*/
void CDC_Flush(void)
{
    uint16_t len;
    uint16_t i;

    if (cdc_tx_idle() == 0U)
    {
        return;
    }

    len = (uint16_t)((g_tx_tail - g_tx_head) & CDC_TX_BUF_MASK);
    if (len == 0U)
    {
        return;
    }
    if (len > CDC_TX_STAGE_SIZE)
    {
        len = CDC_TX_STAGE_SIZE;
    }

    for (i = 0U; i < len; i++)
    {
        g_tx_stage[i] = g_tx_buf[g_tx_head];
        g_tx_head = (uint16_t)((g_tx_head + 1U) & CDC_TX_BUF_MASK);
    }

    (void)USBD_CDC_SetTxBuffer(&hUsbDeviceFS, g_tx_stage, len);
    (void)USBD_CDC_TransmitPacket(&hUsbDeviceFS);
}

/* end of file */
