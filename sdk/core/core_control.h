/**
 * core_control.h — Controls: buttons, switches and sliders in Studio that
 * send commands to the program
 *
 * The Scope's counterpart in the other direction. The program declares its
 * controls once; Studio's Controls pane draws them, and every press, flip or
 * slide arrives here as a new value. The module rides the Scope's link and
 * framing (docs/scope-protocol.md, frame types 0x06 / 0x07 / 0x20): USB CDC,
 * or the Studio Link service on a radio Core.
 *
 * Typical usage:
 *
 *   enum { BEEP = 1, LED = 2, SPEED = 3 };
 *
 *   core_control_button(BEEP, "Beep");
 *   core_control_toggle(LED, "LED", 0);
 *   core_control_slider(SPEED, "Speed", 0, 10, 1, 3);   // min, max, step, start
 *
 *   while (1) {
 *       if (core_control_value(BEEP)) buzz();           // 1 while held in Studio
 *       core_led_set(core_control_value(LED));
 *       motor_speed(core_control_value(SPEED));
 *       core_control_update();                          // or core_scope_update()
 *   }
 *
 * Or react to a change as it lands (from the main loop, inside update()):
 *
 *   static void on_control(uint8_t id, int32_t value) { ... }
 *   core_control_on_change(on_control);
 *
 * Every value is an int32:
 *   button  1 while pressed, 0 on release
 *   toggle  0 / 1
 *   slider  min..max, in whole steps of `step` (the detents)
 *
 * What Studio sends is checked before the program sees it: an unknown id is
 * ignored, a value outside the control's range is clamped and snapped to a
 * detent. Each applied value is reported back, so Studio shows what the
 * device holds. core_control_set() changes a control from the program side
 * and reports it the same way.
 *
 * Received commands. Over USB, Studio's set frames are taken out of the CDC
 * input in the USB interrupt, before the program's own receive path, so
 * core_usb_read() and core_usb_on_receive() never see them. Over BLE they
 * arrive on Studio Control (0x5C03). Either way they are applied in the main
 * loop, by core_control_update() / core_scope_update() / core_scope_pump().
 *
 * BLE ordering. As with core_scope, make the first core_control_* call
 * BEFORE core_ble_init(), so Studio Control joins the GATT table.
 *
 * Production builds. CORE_CONTROL_ENABLED=0, or the Scope compiled out
 * (CORE_SCOPE_ENABLED=0), turns every call into nothing; core_control_value()
 * then reads 0 and core_control_changed() never fires.
 *
 * @studio category control label=Core.Control icon=🎛
 *
 * @studio coverage
 *   id:    control
 *   name:  Controls — commands from Studio
 *   blurb: Momentary buttons, toggles and detent sliders the program
 *          declares, drawn by Studio's Controls pane and sent back over the
 *          Scope link (USB CDC or BLE). Values are validated, applied in the
 *          main loop and reported back.
 */
#ifndef CORE_CONTROL_H
#define CORE_CONTROL_H

#include <stdint.h>
#include "core_scope.h"

#ifndef CORE_CONTROL_ENABLED
#define CORE_CONTROL_ENABLED 1
#endif

/** Most controls a program can declare. The announcement is one frame of at
 * most 255 bytes, 19 per control plus its name, so 8 short names fit. */
#ifndef CORE_CONTROL_MAX
#define CORE_CONTROL_MAX 8
#endif

/** Widget kinds — the wire codes of docs/scope-protocol.md. */
typedef enum {
    CORE_CONTROL_BUTTON = 0, /**< momentary: 1 while held, 0 on release */
    CORE_CONTROL_TOGGLE = 1, /**< 0 / 1 */
    CORE_CONTROL_SLIDER = 2, /**< min..max in steps */
} core_control_kind_t;

/** Called from the main loop (inside update/pump) when Studio changed a control. */
typedef void (*core_control_cb_t)(uint8_t id, int32_t value);

#if CORE_CONTROL_ENABLED && CORE_SCOPE_ENABLED

/**
 * @brief  Start the module. Optional: the first declaration does it. Call it
 *         before core_ble_init() on a radio Core when the declarations come
 *         later, so Studio Control joins the GATT table.
 */
void core_control_init(void);

/**
 * @brief  Declare a control. Prefer the button/toggle/slider wrappers.
 * @param  id     Your number for it, [0..255], unique in the program.
 * @param  kind   Widget kind.
 * @param  name   Label in Studio. Not copied (a string literal).
 * @param  min    Lowest value (slider).
 * @param  max    Highest value (slider).
 * @param  step   Detent spacing (slider), > 0.
 * @param  value  Starting value.
 * @return 0, or -1 when the table or the announcement frame is full, or the
 *         id is taken.
 */
int core_control_add(uint8_t id, core_control_kind_t kind, const char *name, int32_t min,
                     int32_t max, int32_t step, int32_t value);

/**
 * Add a momentary button to Studio's Controls pane. It reads 1 while held,
 * 0 otherwise. Declare once, at startup, then read it with value(id) or
 * catch each press with changed(id).
 * @studio expose category=control icon=🎛 name=button
 * @studio twin partial
 * @param id [0..255] Your number for this control, unique in the program.
 * @param name Label shown in Studio.
 * @return 0, or -1 if the id is taken or there is no room.
 */
int core_control_button(uint8_t id, const char *name);

/**
 * Add an on/off switch to Studio's Controls pane. Declare once, at startup;
 * value(id) reads 1 while it is on.
 * @studio expose category=control name=toggle
 * @studio twin partial
 * @param id [0..255] Your number for this control, unique in the program.
 * @param name Label shown in Studio.
 * @param on {bool} Starting state.
 * @return 0, or -1 if the id is taken or there is no room.
 */
int core_control_toggle(uint8_t id, const char *name, int32_t on);

/**
 * Add a slider with detents to Studio's Controls pane: whole steps of
 * `step` from `min` to `max`. Declare once, at startup; value(id) reads the
 * current position.
 * @studio expose category=control name=slider
 * @studio twin partial
 * @param id [0..255] Your number for this control, unique in the program.
 * @param name Label shown in Studio.
 * @param min Lowest value.
 * @param max Highest value.
 * @param step [1..1000000] Detent spacing.
 * @param value Starting value (snapped to a detent).
 * @return 0, or -1 if the id is taken, the range is empty or there is no room.
 */
int core_control_slider(uint8_t id, const char *name, int32_t min, int32_t max, int32_t step,
                        int32_t value);

/**
 * Current value of a control: 1 / 0 for a button (held) or toggle (on), the
 * position for a slider. 0 for an id that was never declared.
 * @studio expose category=control name=value returns=int
 * @studio twin partial
 * @param id [0..255] The control's id.
 */
int32_t core_control_value(uint8_t id);

/**
 * Did Studio change this control since the last check? True once per
 * change, then false until the next one. For a button, once per press (its
 * release does not count). Use it to act on each button press.
 * @studio expose category=control name=changed returns=bool
 * @studio twin partial
 * @param id [0..255] The control's id.
 */
int core_control_changed(uint8_t id);

/**
 * Change a control from the program (clamped like a change from Studio);
 * Studio's Controls pane shows the new value.
 * @studio expose category=control name=set
 * @studio twin partial
 * @param id [0..255] The control's id.
 * @param value New value.
 */
void core_control_set(uint8_t id, int32_t value);

/** @brief  Run `cb` for each change Studio makes. NULL removes it. */
void core_control_on_change(core_control_cb_t cb);

/** @brief  Apply what Studio sent and announce the controls. = core_scope_pump(). */
static inline void core_control_update(void) { core_scope_pump(); }

#else /* compiled out: every value reads 0 */

static inline int core_control_off_(void) { return 0; }

#define core_control_init()                             ((void)0)
#define core_control_add(id, kind, name, mn, mx, st, v) core_control_off_()
#define core_control_button(id, name)                   core_control_off_()
#define core_control_toggle(id, name, on)               core_control_off_()
#define core_control_slider(id, name, mn, mx, st, v)    core_control_off_()
#define core_control_value(id)                          ((int32_t)0)
#define core_control_changed(id)                        (0)
#define core_control_set(id, v)                         ((void)0)
#define core_control_on_change(cb)                      ((void)0)
#define core_control_update()                           ((void)0)

#endif

#endif /* CORE_CONTROL_H */
