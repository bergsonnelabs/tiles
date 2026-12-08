/**
 * hw-control — Studio's Controls pane driving a Core over USB.
 *
 * Board: any USB Core (Core.ST.L4 as configured). Connect it in Studio: the
 * Controls pane shows a Blink button, an LED switch and a Rate slider, and
 * the Scope plots what they do.
 *
 *   Blink  momentary: the LED flashes fast while it is held
 *   LED    toggle: the LED on or off
 *   Rate   slider 1..10 Hz in steps of 1: the blink rate while Blink is held
 *
 *   make && make flash-dfu
 */

#include "core.h"
#include "core_control.h"
#include "core_led.h"
#include "core_scope.h"

enum { BLINK = 1, LED = 2, RATE = 3 };

static bool    led_on;
static int32_t rate_hz;
static int32_t presses;

static void on_control(uint8_t id, int32_t value)
{
    if (id == BLINK && value) presses++;
}

int main(void)
{
    core_init();
    core_led_init();

    core_control_button(BLINK, "Blink");
    core_control_toggle(LED, "LED", 0);
    core_control_slider(RATE, "Rate", 1, 10, 1, 4);
    core_control_on_change(on_control);

    core_scope_watch(led_on);
    core_scope_watch(rate_hz);
    core_scope_watch(presses);
    core_scope_set_interval_ms(20);

    while (1) {
        rate_hz = core_control_value(RATE);
        if (core_control_value(BLINK)) {
            uint32_t half = 500u / (uint32_t)rate_hz;
            led_on = (core_millis() / half) & 1u;
        } else {
            led_on = core_control_value(LED) != 0;
        }
        if (led_on) core_led_on();
        else core_led_off();
        core_scope_update();
    }
}
