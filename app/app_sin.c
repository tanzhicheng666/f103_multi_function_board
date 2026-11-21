/**
 ******************************************************************************
 * @file    app_sin.c
 * @brief   Sine lookup table -> UART -> VOFA+ waveform.
 *
 *  -- Data format: VOFA+ JustFloat ----------------------------------------
 *    A frame = [float32 little-endian] x channels + [4-byte tail]
 *    The tail is fixed 00 00 80 7F, which is the little-endian byte order of
 *    0x7F800000 = +Inf. VOFA treats it as the "end of this frame" separator.
 *    Omit those 4 bytes and the host keeps buffering without drawing --
 *    this is the most common "connected but no waveform".
 *
 *  -- Bandwidth budget (don't skip this) ----------------------------------
 *    One channel is 4 + 4 = 8 bytes per frame, one frame per 1ms -> 8000 B/s
 *    The 115200 8N1 limit is 115200 / 10 = 11520 B/s, about 70% used.
 *    In other words this link is already fairly full:
 *      - Don't printf for debugging on top of it: ASCII gets inserted into
 *        the float stream and scrambles the frames.
 *      - The TX ring buffer is only 256 bytes, enough for 32ms. Don't add
 *        long blocking in the main loop.
 *      - If it's too tight, change the send period to 2ms (halve the waveform
 *        frequency), or raise the baud rate to 460800.
 *
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#include "app_sin.h"
#include "bsp_uart.h"
#include <string.h>

/*==============================================================================
 * VOFA+ JustFloat frame tail
 *============================================================================*/
static const uint8_t VOFA_TAIL[4] = { 0x00U, 0x00U, 0x80U, 0x7FU };

/*==============================================================================
 * Sine table: sin(2*pi*k/100), amplitude +/-1.0
 *
 *   Stored directly as float, so the interrupt only does a lookup, no floating
 *   point math. The M3 has no FPU; floats are all software-emulated (a single
 *   divide takes hundreds of cycles). Anything that can be precomputed in the
 *   table must never be computed in the interrupt.
 *============================================================================*/
static const float s_sin_tab[APP_SIN_TAB_LEN] = {
    /*   0 */   0.00000f,   0.06279f,   0.12533f,   0.18738f,   0.24869f,
    /*   5 */   0.30902f,   0.36812f,   0.42578f,   0.48175f,   0.53583f,
    /*  10 */   0.58779f,   0.63742f,   0.68455f,   0.72897f,   0.77051f,
    /*  15 */   0.80902f,   0.84433f,   0.87631f,   0.90483f,   0.92978f,
    /*  20 */   0.95106f,   0.96858f,   0.98229f,   0.99211f,   0.99803f,
    /*  25 */   1.00000f,   0.99803f,   0.99211f,   0.98229f,   0.96858f,
    /*  30 */   0.95106f,   0.92978f,   0.90483f,   0.87631f,   0.84433f,
    /*  35 */   0.80902f,   0.77051f,   0.72897f,   0.68455f,   0.63742f,
    /*  40 */   0.58779f,   0.53583f,   0.48175f,   0.42578f,   0.36812f,
    /*  45 */   0.30902f,   0.24869f,   0.18738f,   0.12533f,   0.06279f,
    /*  50 */   0.00000f,  -0.06279f,  -0.12533f,  -0.18738f,  -0.24869f,
    /*  55 */  -0.30902f,  -0.36812f,  -0.42578f,  -0.48175f,  -0.53583f,
    /*  60 */  -0.58779f,  -0.63742f,  -0.68455f,  -0.72897f,  -0.77051f,
    /*  65 */  -0.80902f,  -0.84433f,  -0.87631f,  -0.90483f,  -0.92978f,
    /*  70 */  -0.95106f,  -0.96858f,  -0.98229f,  -0.99211f,  -0.99803f,
    /*  75 */  -1.00000f,  -0.99803f,  -0.99211f,  -0.98229f,  -0.96858f,
    /*  80 */  -0.95106f,  -0.92978f,  -0.90483f,  -0.87631f,  -0.84433f,
    /*  85 */  -0.80902f,  -0.77051f,  -0.72897f,  -0.68455f,  -0.63742f,
    /*  90 */  -0.58779f,  -0.53583f,  -0.48175f,  -0.42578f,  -0.36812f,
    /*  95 */  -0.30902f,  -0.24869f,  -0.18738f,  -0.12533f,  -0.06279f,
};

static uint16_t s_idx;

/*==============================================================================
 *  Function: void app_sin_init(void)
 *============================================================================*/
void app_sin_init(void)
{
    s_idx = 0U;
}

/*==============================================================================
 *  Function: void app_sin_tick_1ms(void)        -- interrupt context
 *  brief:    Take one table point, pack it into a JustFloat frame and queue it
 *            for TX; returns as soon as it's queued.
 *
 *            Only "lookup + byte-wise copy + enqueue": no float math, no
 *            waiting. That is the precondition for putting it in an interrupt.
 *============================================================================*/
void app_sin_tick_1ms(void)
{
    uint8_t  frame[8];
    uint32_t bits;

    /* Copy the float bitwise into an integer. Don't write *(uint32_t *)&f --
       that violates strict aliasing, and with -O2 the compiler is allowed to
       optimize this whole thing away. memcpy is the standard-guaranteed form,
       and the compiler recognizes it, so it won't actually call the library. */
    memcpy(&bits, &s_sin_tab[s_idx], sizeof(bits));

    frame[0] = (uint8_t)( bits        & 0xFFU);   /* little-endian: low byte first */
    frame[1] = (uint8_t)((bits >> 8)  & 0xFFU);
    frame[2] = (uint8_t)((bits >> 16) & 0xFFU);
    frame[3] = (uint8_t)((bits >> 24) & 0xFFU);
    frame[4] = VOFA_TAIL[0];
    frame[5] = VOFA_TAIL[1];
    frame[6] = VOFA_TAIL[2];
    frame[7] = VOFA_TAIL[3];

    (void)bsp_uart_send(frame, sizeof(frame));    /* drops on a full buffer, never blocks */

    if (++s_idx >= APP_SIN_TAB_LEN) {
        s_idx = 0U;                               /* wrap back to the start */
    }
}

/*==============================================================================
 *  About changing the frequency
 *
 *  The current scheme makes "table length = one period", so the frequency is
 *  locked to the table length: 1000/N Hz. For continuously adjustable
 *  frequency (e.g. 0.1Hz steps), switch to a phase accumulator (DDS):
 *
 *      #define PHASE_BITS   32
 *      static uint32_t phase;
 *      static const uint32_t step = (uint32_t)((double)APP_SIN_TAB_LEN
 *                                    * freq * 4294967296.0 / 1000.0)
 *      phase += step;
 *      idx = (uint16_t)((phase >> 24) % APP_SIN_TAB_LEN);
 *
 *  But note that this then requires modulo (a table length of 100 isn't a
 *  power of 2). Change the length to 128 or 256 to use & (LEN-1) instead of %.
 *  One modulo per 1ms isn't expensive anyway, so get it running first.
 *============================================================================*/

/* end of file */
