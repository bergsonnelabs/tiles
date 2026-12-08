/* Host harness for tools/test_core_control.py — compiles sdk/core/core_control.c
 * and core_scope.c with the host cc against a scripted link and a fake clock.
 * Studio's set frames are fed in with core_control_receive_(). Output records:
 *
 *   'P' u16 len bytes   one link write
 *   'C' u8 id i32 value one on_change callback
 *   'V' u8 id i32 value core_control_value() at a checkpoint
 *   'R' i32 rc          a return code the test checks
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "core_control.h"

void core_control_receive_(const uint8_t *data, uint16_t len);

static uint32_t g_ms;
uint32_t core_millis(void) { return g_ms; }

static int g_ready = 1;

static void rec(char tag, const void *p, uint16_t n)
{
    fputc(tag, stdout);
    fwrite(&n, 2, 1, stdout);
    fwrite(p, 1, n, stdout);
}

static int link_ready(void) { return g_ready; }
static int link_write(const uint8_t *buf, uint16_t len)
{
    rec('P', buf, len);
    return len;
}

static core_scope_link_t g_link = { 0, link_ready, link_write, 512, 0 };

static void id_value(char tag, uint8_t id, int32_t v)
{
    uint8_t b[5];
    b[0] = id;
    memcpy(&b[1], &v, 4);
    rec(tag, b, 5);
}

static void on_change(uint8_t id, int32_t v) { id_value('C', id, v); }

static void check(uint8_t id) { id_value('V', id, core_control_value(id)); }

static void rc(int32_t r) { rec('R', &r, 4); }

/* Hex string from the test: the bytes Studio would send. */
static void studio(const char *hex)
{
    uint8_t b[256];
    uint16_t n = 0;
    while (hex[0] && hex[1] && n < sizeof b) {
        unsigned v;
        sscanf(hex, "%2x", &v);
        b[n++] = (uint8_t)v;
        hex += 2;
    }
    core_control_receive_(b, n);
}

static void declare(void)
{
    core_scope_set_link(&g_link);
    core_control_on_change(on_change);
    rc(core_control_button(1, "Beep"));
    rc(core_control_toggle(2, "LED", 1));
    rc(core_control_slider(3, "Speed", 0, 10, 2, 3)); /* 3 snaps to 4 */
}

int main(int argc, char **argv)
{
    /* argv: scenario, then steps: "pump", "ms=<n>", "set=<hex>", "v=<id>",
     * "local=<id>:<value>", "changed=<id>", "unready", "ready", "scope" */
    (void)argc;
    if (!strcmp(argv[1], "limits")) {
        core_scope_set_link(&g_link);
        rc(core_control_button(1, "a"));
        rc(core_control_button(1, "dup"));
        rc(core_control_slider(2, "zero step", 0, 10, 0, 0));
        for (int i = 10; i < 10 + CORE_CONTROL_MAX; i++) rc(core_control_button((uint8_t)i, "x"));
        return 0;
    }
    static int32_t scoped;
    declare();
    for (int i = 2; i < argc; i++) {
        const char *a = argv[i];
        if (!strcmp(a, "pump")) core_control_update();
        else if (!strncmp(a, "ms=", 3)) g_ms = (uint32_t)atoi(a + 3);
        else if (!strncmp(a, "set=", 4)) studio(a + 4);
        else if (!strncmp(a, "v=", 2)) check((uint8_t)atoi(a + 2));
        else if (!strncmp(a, "changed=", 8)) rc(core_control_changed((uint8_t)atoi(a + 8)));
        else if (!strncmp(a, "local=", 6)) {
            int id, v;
            sscanf(a + 6, "%d:%d", &id, &v);
            core_control_set((uint8_t)id, v);
        } else if (!strcmp(a, "unready")) g_ready = 0;
        else if (!strcmp(a, "ready")) g_ready = 1;
        else if (!strcmp(a, "scope")) core_scope_watch(scoped);
        else if (!strcmp(a, "update")) core_scope_update();
    }
    return 0;
}
