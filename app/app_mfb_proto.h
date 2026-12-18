/**
 ******************************************************************************
 * @file    app_mfb_proto.h
 * @brief   MFB Studio USB CDC command protocol: framing and CRC16.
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
#ifndef __APP_MFB_PROTO_H
#define __APP_MFB_PROTO_H

#include <stdint.h>

#define MFB_PROTO_SOF1          0xAAU
#define MFB_PROTO_SOF2          0x55U
#define MFB_PROTO_MAX_PAYLOAD   80U
#define MFB_PROTO_MAX_FRAME     (5U + MFB_PROTO_MAX_PAYLOAD + 2U)

/* ---- Parser state ---- */
typedef struct
{
    uint8_t  state;
    uint8_t  cmd;
    uint8_t  seq;
    uint8_t  len;
    uint8_t  index;
    uint16_t crc;
    uint8_t  crc_lo;
    uint8_t  crc_hi;
    uint8_t  payload[MFB_PROTO_MAX_PAYLOAD];
} stc_mfb_parser;

/* ---- Parser ---- */
void     mfb_proto_parser_init(stc_mfb_parser *parser);
uint8_t  mfb_proto_parse_byte(stc_mfb_parser *parser, uint8_t byte);

/* ---- Frame transmit over USB CDC ---- */
void     mfb_proto_send_frame(uint8_t cmd, uint8_t seq,
                              const uint8_t *payload, uint8_t len);

/* ---- CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF) ---- */
uint16_t mfb_proto_crc16(const uint8_t *data, uint16_t len);

#endif /* __APP_MFB_PROTO_H */

/* end of file */
