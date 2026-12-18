/**
 ******************************************************************************
 * @file    app_mfb_proto.c
 * @brief   MFB Studio USB CDC command protocol: streaming parser and sender.
 *
 *          Frame layout (little-endian CRC):
 *            [0..1]   SOF = AA 55
 *            [2]      CMD
 *            [3]      SEQ
 *            [4]      LEN (0 .. MFB_PROTO_MAX_PAYLOAD)
 *            [5..]    PAYLOAD
 *            [..+1]   CRC16-CCITT-FALSE over CMD, SEQ, LEN and PAYLOAD
 *
 * @author  Tim
 * @date    2026-12-18
 ******************************************************************************
 */
#include "app_mfb_proto.h"
#include "usbd_cdc_if.h"
#include <string.h>

/* ---- Parser states ---- */
#define PARSER_SOF1      0U
#define PARSER_SOF2      1U
#define PARSER_CMD       2U
#define PARSER_SEQ       3U
#define PARSER_LEN       4U
#define PARSER_PAYLOAD   5U
#define PARSER_CRC_LO    6U
#define PARSER_CRC_HI    7U

/*==============================================================================
 *  Function: static uint16_t crc16_update(uint16_t crc, uint8_t data)
 *  brief:    Feed one byte into CRC16-CCITT-FALSE.
 *============================================================================*/
static uint16_t crc16_update(uint16_t crc, uint8_t data)
{
    uint8_t bit;

    crc ^= (uint16_t)((uint16_t)data << 8U);
    for (bit = 0U; bit < 8U; bit++)
    {
        if ((crc & 0x8000U) != 0U)
        {
            crc = (uint16_t)((crc << 1U) ^ 0x1021U);
        }
        else
        {
            crc = (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

/*==============================================================================
 *  Function: uint16_t mfb_proto_crc16(const uint8_t *data, uint16_t len)
 *============================================================================*/
uint16_t mfb_proto_crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;

    for (i = 0U; i < len; i++)
    {
        crc = crc16_update(crc, data[i]);
    }
    return crc;
}

/*==============================================================================
 *  Function: void mfb_proto_parser_init(stc_mfb_parser *parser)
 *============================================================================*/
void mfb_proto_parser_init(stc_mfb_parser *parser)
{
    if (parser == NULL)
    {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    parser->state = PARSER_SOF1;
}

/*==============================================================================
 *  Function: uint8_t mfb_proto_parse_byte(stc_mfb_parser *parser,
 *                                         uint8_t byte)
 *  brief:    Feed one CDC byte. Returns 1 when a complete, CRC-valid frame is
 *            ready in parser->cmd / seq / len / payload.
 *============================================================================*/
uint8_t mfb_proto_parse_byte(stc_mfb_parser *parser, uint8_t byte)
{
    if (parser == NULL)
    {
        return 0U;
    }

    switch (parser->state)
    {
        case PARSER_SOF1:
            if (byte == MFB_PROTO_SOF1)
            {
                parser->state = PARSER_SOF2;
            }
            break;

        case PARSER_SOF2:
            if (byte == MFB_PROTO_SOF2)
            {
                parser->state = PARSER_CMD;
            }
            else if (byte == MFB_PROTO_SOF1)
            {
                parser->state = PARSER_SOF2;
            }
            else
            {
                parser->state = PARSER_SOF1;
            }
            break;

        case PARSER_CMD:
            parser->cmd = byte;
            parser->crc = crc16_update(0xFFFFU, byte);
            parser->state = PARSER_SEQ;
            break;

        case PARSER_SEQ:
            parser->seq = byte;
            parser->crc = crc16_update(parser->crc, byte);
            parser->state = PARSER_LEN;
            break;

        case PARSER_LEN:
            parser->len = byte;
            if (parser->len > MFB_PROTO_MAX_PAYLOAD)
            {
                parser->state = PARSER_SOF1;
                break;
            }
            parser->crc = crc16_update(parser->crc, byte);
            parser->index = 0U;
            parser->state = (parser->len == 0U) ? PARSER_CRC_LO
                                                : PARSER_PAYLOAD;
            break;

        case PARSER_PAYLOAD:
            parser->payload[parser->index] = byte;
            parser->index++;
            parser->crc = crc16_update(parser->crc, byte);
            if (parser->index >= parser->len)
            {
                parser->state = PARSER_CRC_LO;
            }
            break;

        case PARSER_CRC_LO:
            parser->crc_lo = byte;
            parser->state = PARSER_CRC_HI;
            break;

        case PARSER_CRC_HI:
            parser->crc_hi = byte;
            parser->state = PARSER_SOF1;
            if ((uint16_t)((uint16_t)parser->crc_lo |
                           ((uint16_t)parser->crc_hi << 8U)) == parser->crc)
            {
                return 1U;
            }
            break;

        default:
            parser->state = PARSER_SOF1;
            break;
    }
    return 0U;
}

/*==============================================================================
 *  Function: void mfb_proto_send_frame(uint8_t cmd, uint8_t seq,
 *                                      const uint8_t *payload, uint8_t len)
 *  brief:    Build a frame and queue it to the CDC TX ring, then kick flush.
 *============================================================================*/
void mfb_proto_send_frame(uint8_t cmd, uint8_t seq,
                          const uint8_t *payload, uint8_t len)
{
    uint8_t  frame[MFB_PROTO_MAX_FRAME];
    uint16_t crc;
    uint16_t total;

    if (len > MFB_PROTO_MAX_PAYLOAD)
    {
        return;
    }

    frame[0] = MFB_PROTO_SOF1;
    frame[1] = MFB_PROTO_SOF2;
    frame[2] = cmd;
    frame[3] = seq;
    frame[4] = len;
    if ((payload != NULL) && (len > 0U))
    {
        memcpy(&frame[5], payload, len);
    }

    crc = mfb_proto_crc16(&frame[2], (uint16_t)(3U + (uint16_t)len));
    frame[5U + len] = (uint8_t)(crc & 0xFFU);
    frame[6U + len] = (uint8_t)(crc >> 8U);

    total = (uint16_t)(7U + (uint16_t)len);
    if (CDC_TxFree() < total)
    {
        return;                 /* never queue a partial frame */
    }
    (void)CDC_Write(frame, total);
    CDC_Flush();
}

/* end of file */
