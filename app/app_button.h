/**
 ******************************************************************************
 * @file    app_button.h
 * @brief   Multi-button state machine -- debounce, short press, long press.
 *          The F103 board has BUTTON_LEFT(PB4) / BUTTON_RIGHT(PB5), externally
 *          pulled up, pressed = low level (polarity is normalized in bsp_gpio,
 *          so it doesn't matter here).
 *
 *          Call app_button_scan() every 10 ms.
 *          Events are single-valued; short and long press are mutually
 *          exclusive, so compare with == directly; the event clears after read.
 *          For "active while held" (jog / continuous adjustment), use
 *          app_button_is_down().
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#ifndef __APP_BUTTON_H
#define __APP_BUTTON_H

#include <stdint.h>

/* ---- Button IDs: add a new button here ---- */
typedef enum {
    BTN_LEFT = 0,
    BTN_RIGHT,
    BTN_ID_MAX              /* must always stay last; means the button count */
} btn_id_t;

/* ---- Timing parameters (in ms) ---- */
#define BTN_SCAN_MS      10U    /* app_button_scan() call period              */
#define BTN_DEBOUNCE_MS  20U    /* debounce window: pressed this long to count */
#define BTN_LONG_MS     800U    /* long-press threshold                       */

/* ---- Event: single value, short and long press are exclusive, so compare with == ---- */
#define BTN_EVT_NONE     0U     /* no event                                   */
#define BTN_EVT_SHORT    1U     /* short press: released within 800ms of press */
#define BTN_EVT_LONG     2U     /* long press: held over 800ms, reported once  */

/* ---- API ---- */
void    app_button_init(void);              /* must be after bsp_gpio_init() */
void    app_button_scan(void);              /* call every 10ms              */

/* Get the event of a button, cleared automatically after read; returns
   BTN_EVT_NONE when there is no event */
uint8_t app_button_get_event(uint8_t id);

/* Get any button with a pending event: returns 1 and fills *id / *evt, clearing
   that button's event. It is "take and clear", so while (app_button_fetch(&id,
   &evt)) loops at most BTN_ID_MAX times and then returns 0 to exit -- it is not
   a wait loop and never hangs. With only two or three buttons and a preference
   for the direct style, just use app_button_get_event(). */
uint8_t app_button_fetch(uint8_t *id, uint8_t *evt);

/* Whether the button is currently held (already debounced). This is "state",
   not "event": it is unaffected by the two read functions above and can be
   queried at any time. Use for jog / continuous adjustment. */
uint8_t app_button_is_down(uint8_t id);

#endif /* __APP_BUTTON_H */

/* end of file */
