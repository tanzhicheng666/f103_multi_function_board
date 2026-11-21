/**
 ******************************************************************************
 * @file    app_sin.h
 * @brief   Sine lookup table -- one point per 1ms, sent over the UART to be
 *          plotted by VOFA+.
 *
 *          Output frequency = sample rate / table length = 1000Hz / APP_SIN_TAB_LEN
 *          The table length is currently 100, i.e. a 10Hz sine.
 *
 *          There are two ways to change the frequency:
 *            Coarse -- change APP_SIN_TAB_LEN. The available frequencies are
 *                      1000/N, so only N = 100/50/25/20... give integer Hz.
 *            Fine   -- switch to a phase accumulator (DDS), the frequency is
 *                      continuously adjustable, see the note at the end of
 *                      app_sin.c.
 *
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#ifndef __APP_SIN_H
#define __APP_SIN_H

#include <stdint.h>

/* ---- Table length: determines the output frequency. At a 1000Hz sample
        rate, frequency = 1000 / APP_SIN_TAB_LEN (Hz) ---- */
#define APP_SIN_TAB_LEN   100U

/* ---- Init. May be called before or after bsp_timer4_init(), but must happen
        before the callback is invoked ---- */
void app_sin_init(void);

/* ---- 1ms tick. Usage: bsp_timer4_reg_cb(app_sin_tick_1ms); ---- */
void app_sin_tick_1ms(void);

#endif /* __APP_SIN_H */

/* end of file */
