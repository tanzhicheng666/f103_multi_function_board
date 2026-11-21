/**
 ******************************************************************************
 * @file    app_button.c
 * @brief   Multi-button state machine -- non-blocking debounce + short/long press.
 *
 *          Each button has its own independent state machine:
 *            IDLE ->(press)-> DEBOUNCE ->(20ms)-> PRESS ->(>=800ms)-> LONG
 *              ^               |(bounce)          |(release)          |
 *              +---------------+                   +- SHORT -> IDLE   |
 *              ^                                                    |
 *              +----------- release (no event reported) -------------+
 *
 *          Events are single-valued: short and long press are exclusive, so
 *          compare with == directly.
 *          "Active while held" requirements use app_button_is_down(), which is
 *          state, not event.
 *
 *          All hardware access goes through bsp_gpio; this file touches neither
 *          HAL nor pins.
 *          Call app_button_scan() every 10ms.
 * @author  Tim
 * @date    2026-09-30
 ******************************************************************************
 */
#include "app_button.h"
#include "bsp_gpio.h"
#include "bsp_systick.h"

/*==============================================================================
 * Button read dispatch table
 *   Add a button = add an ID to btn_id_t + add a row here + add a read
 *   function in bsp_gpio. The app only knows "which read function for which
 *   button"; port/pin/polarity all live in bsp.
 *============================================================================*/
typedef uint8_t (*btn_read_fn_t)(void);

static const btn_read_fn_t s_read[BTN_ID_MAX] = {
    bsp_button_left_read,     /* BTN_LEFT  */
    bsp_button_right_read,    /* BTN_RIGHT */
};

/* Compile-time check: the number of entries must equal BTN_ID_MAX.
   If a row is missing, C pads it with 0, the function pointer becomes NULL,
   and calling it is an immediate HardFault. This catches it. */
typedef char btn_table_size_check[(sizeof(s_read) / sizeof(s_read[0]) == BTN_ID_MAX) ? 1 : -1];

/*==============================================================================
 * Runtime state of each button
 *============================================================================*/
enum {
    ST_IDLE = 0,
    ST_DEBOUNCE,            /* inside the debounce window, waiting for a stable level */
    ST_PRESS,               /* press confirmed, timing the long-press duration      */
    ST_LONG                 /* long press fired, waiting for release (no event then) */
};

typedef struct {
    uint8_t  state;
    uint8_t  event;         /* pending event (single value), cleared after read      */
    uint32_t entry_tick;    /* tick when the current state was entered               */
} btn_ctx_t;

static btn_ctx_t s_btn[BTN_ID_MAX];

/*==============================================================================
 *  Function: static uint32_t now_ms(void)
 *  brief:    Get the 1ms timebase. Goes through bsp_systick so the app layer
 *            doesn't depend on HAL directly
 *============================================================================*/
static uint32_t now_ms(void)
{
    uint32_t t;

    t = bsp_get_tick();
    return t;
}

/*==============================================================================
 *  Function: static void button_fsm(uint8_t id, uint32_t now)
 *  brief:    Advance a single button's state machine
 *============================================================================*/
static void button_fsm(uint8_t id, uint32_t now)
{
    btn_ctx_t *b    = &s_btn[id];
    uint8_t    down = s_read[id]();     /* 1 = pressed (already normalized in bsp) */

    switch (b->state) {

    /* ---- IDLE: wait for a press ---- */
    case ST_IDLE:
        if (down != 0U) {
            b->state      = ST_DEBOUNCE;
            b->entry_tick = now;
        }
        break;

    /* ---- DEBOUNCE: confirm it isn't a bounce ---- */
    case ST_DEBOUNCE:
        if (down == 0U) {                       /* bounced back up -> discard */
            b->state = ST_IDLE;
        } else if ((now - b->entry_tick) >= BTN_DEBOUNCE_MS) {
            b->state      = ST_PRESS;           /* press confirmed, start timing long press */
            b->entry_tick = now;
        }
        break;

    /* ---- PRESS: time the long-press duration ---- */
    case ST_PRESS:
        if (down == 0U) {                       /* released before long press -> short press */
            b->state = ST_IDLE;
            b->event = BTN_EVT_SHORT;
        } else if ((now - b->entry_tick) >= BTN_LONG_MS) {
            b->state = ST_LONG;
            b->event = BTN_EVT_LONG;
        }
        break;

    /* ---- LONG: long press already reported, only waiting for release. Release reports nothing ---- */
    case ST_LONG:
        if (down == 0U) {
            b->state = ST_IDLE;
        }
        break;

    default:
        b->state = ST_IDLE;
        break;
    }
}

/*==============================================================================
 *  Function: void app_button_init(void)
 *============================================================================*/
void app_button_init(void)
{
    uint8_t i;

    bsp_gpio_init();        /* idempotent; calling it again after main.c is fine */

    for (i = 0U; i < (uint8_t)BTN_ID_MAX; i++) {
        s_btn[i].state      = ST_IDLE;
        s_btn[i].event      = BTN_EVT_NONE;
        s_btn[i].entry_tick = 0U;
    }
}

/*==============================================================================
 *  Function: void app_button_scan(void)
 *  brief:    Scan all buttons. Called at a fixed period, 10 ms recommended.
 *============================================================================*/
void app_button_scan(void)
{
    uint32_t now = now_ms();
    uint8_t  i;

    for (i = 0U; i < (uint8_t)BTN_ID_MAX; i++) {
        button_fsm(i, now);
    }
}

/*==============================================================================
 *  Function: uint8_t app_button_get_event(uint8_t id)
 *  Return:   event (single value), cleared automatically after read
 *============================================================================*/
uint8_t app_button_get_event(uint8_t id)
{
    uint8_t e;

    if (id >= (uint8_t)BTN_ID_MAX) {
        return BTN_EVT_NONE;
    }

    e = s_btn[id].event;
    s_btn[id].event = BTN_EVT_NONE;
    return e;
}

/*==============================================================================
 *  Function: uint8_t app_button_fetch(uint8_t *id, uint8_t *evt)
 *  Return:   1 = an event was taken, 0 = none
 *============================================================================*/
uint8_t app_button_fetch(uint8_t *id, uint8_t *evt)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)BTN_ID_MAX; i++) {
        if (s_btn[i].event != BTN_EVT_NONE) {
            *id  = i;
            *evt = s_btn[i].event;
            s_btn[i].event = BTN_EVT_NONE;
            return 1U;
        }
    }
    return 0U;
}

/*==============================================================================
 *  Function: uint8_t app_button_is_down(uint8_t id)
 *  Return:   1 = currently held (already debounced)
 *============================================================================*/
uint8_t app_button_is_down(uint8_t id)
{
    if (id >= (uint8_t)BTN_ID_MAX) {
        return 0U;
    }
    return ((s_btn[id].state == ST_PRESS) || (s_btn[id].state == ST_LONG)) ? 1U : 0U;
}

/* end of file */
