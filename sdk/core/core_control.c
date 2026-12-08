/**
 * core_control.c — Controls: commands from Studio to the program
 *
 * Wire format: docs/scope-protocol.md (0x06 controls, 0x07 value, 0x20 set).
 * Outgoing frames go through core_scope's staging (core_scope_frames.h), so
 * they share its link, seq counter and pacing. Incoming set frames arrive in
 * an interrupt (USB) or a stack callback (BLE); they are checked there and
 * parked per control, then applied from the main loop by core_scope_pump().
 */
#include "core_control.h"

#if CORE_CONTROL_ENABLED && CORE_SCOPE_ENABLED

#include <string.h>

#include "core_caps.h"
#include "core_scope_frames.h"

#define CTL_FRAME_CONTROLS 0x06u /* device -> host: the control list    */
#define CTL_FRAME_VALUE    0x07u /* device -> host: one control's value */
#define CTL_FRAME_SET      0x20u /* host -> device: set one control     */
#define CTL_FIXED          19u   /* kind id min max step value name_len */
#define CTL_MAX_PAYLOAD    255u
#define CTL_ANNOUNCE_MS    1000u
#define CTL_NAME_MAX       40u

_Static_assert(CORE_CONTROL_MAX >= 1 && CORE_CONTROL_MAX <= 13,
               "the announcement frame holds at most 13 controls");

typedef struct {
    const char       *name;
    int32_t           min, max, step;
    int32_t           start;      /* declared value: part of the layout id */
    volatile int32_t  value;
    volatile int32_t  pending;    /* parked by the receive path */
    volatile uint8_t  has_pending;
    volatile uint8_t  pressed;    /* button: a press landed (kept if its release overtakes it) */
    uint8_t           id;
    uint8_t           kind;
    uint8_t           changed;    /* core_control_changed() edge */
    uint8_t           report;     /* value frame owed to the host */
} ctl_t;

static ctl_t             s_ctl[CORE_CONTROL_MAX];
static uint8_t           s_count;
static uint16_t          s_payload = 2; /* layout_id, count */
static uint8_t           s_layout_id;
static uint8_t           s_announce_due;
static uint32_t          s_announce_ms;
static core_control_cb_t s_cb;
static uint8_t           s_inited;

/* ---- Helpers ---- */

static void put_i32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)u;
    p[1] = (uint8_t)(u >> 8);
    p[2] = (uint8_t)(u >> 16);
    p[3] = (uint8_t)(u >> 24);
}

static int32_t get_i32(const uint8_t *p)
{
    return (int32_t)((uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
                     ((uint32_t)p[3] << 24));
}

static uint8_t name_len(const char *name)
{
    size_t n = strlen(name);
    if (n > CTL_NAME_MAX) {
        n = CTL_NAME_MAX;
        /* Never cut a UTF-8 sequence in half: back off its continuation bytes. */
        while (n && ((uint8_t)name[n] & 0xC0u) == 0x80u) n--;
    }
    return (uint8_t)n;
}

static ctl_t *find(uint8_t id)
{
    for (uint8_t i = 0; i < s_count; i++)
        if (s_ctl[i].id == id) return &s_ctl[i];
    return 0;
}

/* Clamp into range and snap to the nearest detent. */
static int32_t legal(const ctl_t *c, int32_t v)
{
    if (c->kind != CORE_CONTROL_SLIDER) return v ? 1 : 0;
    int32_t lo = c->min < c->max ? c->min : c->max;
    int32_t hi = c->min < c->max ? c->max : c->min;
    if (v <= lo) return lo;
    if (v >= hi) {
        int64_t top = lo + (((int64_t)hi - lo) / c->step) * c->step;
        return (int32_t)top;
    }
    int64_t k = ((int64_t)v - lo + c->step / 2) / c->step;
    int64_t s = lo + k * c->step;
    if (s > hi) s -= c->step;
    return (int32_t)s;
}

/* One control's descriptor, as announced. `value` is the declared start for
 * the layout id and the live value on the wire. */
static uint16_t descriptor(const ctl_t *c, int32_t value, uint8_t *out)
{
    uint8_t n = name_len(c->name);
    out[0] = c->kind;
    out[1] = c->id;
    put_i32(&out[2], c->min);
    put_i32(&out[6], c->max);
    put_i32(&out[10], c->step);
    put_i32(&out[14], value);
    out[18] = n;
    memcpy(&out[19], c->name, n);
    return (uint16_t)(CTL_FIXED + n);
}

static void relayout(void)
{
    uint8_t buf[CTL_FIXED + CTL_NAME_MAX];
    uint8_t crc = core_scope_crc8_(0, &s_count, 1);
    for (uint8_t i = 0; i < s_count; i++) {
        uint16_t n = descriptor(&s_ctl[i], s_ctl[i].start, buf);
        crc = core_scope_crc8_(crc, buf, n);
    }
    s_layout_id = crc;
    s_announce_due = 1;
}

/* ---- Receive (ISR / BLE callback context) ---- */

/* Check one set frame and park its value. 1 = it was a valid set frame. */
static int take_set(const uint8_t *f, uint16_t len)
{
    if (len < 11u || f[0] != 0xA5u || f[1] != 0x53u || f[2] != CTL_FRAME_SET || f[4] != 5u)
        return 0;
    if (core_scope_crc8_(0, &f[2], 8) != f[10]) return 0;
    ctl_t *c = find(f[5]);
    if (c) {
        int32_t v = get_i32(&f[6]);
        c->pending = v;
        c->has_pending = 1;
        if (c->kind == CORE_CONTROL_BUTTON && v) c->pressed = 1;
    }
    return 1; /* a well-formed frame for no control is still ours */
}

#if (defined(BLE_ENABLED) && BLE_ENABLED) || defined(CORE_SCOPE_HOST_TEST)
/* BLE writes may carry several frames back to back. */
static void take_all(const uint8_t *data, uint16_t len)
{
    while (len >= 11u) {
        if (take_set(data, len)) {
            data += 11;
            len = (uint16_t)(len - 11u);
        } else {
            data++;
            len--;
        }
    }
}
#endif

/* ---- Main loop (core_scope_pump) ---- */

static void stage_value(ctl_t *c)
{
    uint8_t p[5];
    p[0] = c->id;
    put_i32(&p[1], c->value);
    if (core_scope_stage_frame_(CTL_FRAME_VALUE, p, 5) == 0) c->report = 0;
}

static void service(uint32_t now, int fresh)
{
    for (uint8_t i = 0; i < s_count; i++) {
        ctl_t *c = &s_ctl[i];
        if (!c->has_pending) continue;
        c->has_pending = 0; /* first: a set landing after this is applied next pump */
        int32_t v = legal(c, c->pending);
        c->report = 1;      /* echo even an unchanged value: Studio waits for it */
        if (c->pressed) {
            c->pressed = 0;
            if (v == 0 && c->value == 0) {
                /* A click whose release arrived before this pump: the program
                 * still gets the press. */
                c->changed = 1;
                if (s_cb) {
                    s_cb(c->id, 1);
                    s_cb(c->id, 0);
                }
                continue;
            }
        }
        if (v == c->value) continue;
        c->value = v;
        /* A button's changed() edge is its press, not its release. */
        if (c->kind != CORE_CONTROL_BUTTON || v) c->changed = 1;
        if (s_cb) s_cb(c->id, v);
    }

    if (fresh || s_announce_due || (now - s_announce_ms) >= CTL_ANNOUNCE_MS) {
        uint8_t p[CTL_MAX_PAYLOAD];
        uint16_t n = 2;
        p[0] = s_layout_id;
        p[1] = s_count;
        for (uint8_t i = 0; i < s_count; i++) n = (uint16_t)(n + descriptor(&s_ctl[i], s_ctl[i].value, &p[n]));
        if (core_scope_stage_frame_(CTL_FRAME_CONTROLS, p, (uint8_t)n) == 0) {
            s_announce_due = 0;
            s_announce_ms = now;
            /* The announcement carries every value: nothing else is owed. */
            for (uint8_t i = 0; i < s_count; i++) s_ctl[i].report = 0;
        }
    }

    for (uint8_t i = 0; i < s_count; i++)
        if (s_ctl[i].report) stage_value(&s_ctl[i]);
}

/* ---- Links ---- */

#if CORE_HAS_USB && !defined(CORE_SCOPE_HOST_TEST)
#include "core_usb.h"
static int usb_sink(const uint8_t *frame, uint16_t len) { return take_set(frame, len); }
#endif

#if defined(BLE_ENABLED) && BLE_ENABLED && !defined(CORE_SCOPE_HOST_TEST)
#include "core_ble.h"
#include "ble_studio_link.h"

static void ble_on_write(const uint8_t *data, uint16_t len, void *ctx)
{
    (void)ctx;
    take_all(data, len);
}

static void ble_attach(uint16_t svc)
{
    (void)core_ble_add_char_id(svc, "Studio Control", STUDIO_LINK_CONTROL_ID, CORE_BLE_WRITE,
                               CORE_BLE_BYTES(32), ble_on_write, 0);
}
#endif

#ifdef CORE_SCOPE_HOST_TEST
/* The host harness plays Studio: feed it bytes as if they had arrived. */
void core_control_receive_(const uint8_t *data, uint16_t len) { take_all(data, len); }
#endif

void core_control_init(void)
{
    if (s_inited) return;
    s_inited = 1;
    core_scope_attach_extra_(service);
#if CORE_HAS_USB && !defined(CORE_SCOPE_HOST_TEST)
    port_core_usb_control_sink(usb_sink);
#endif
#if defined(BLE_ENABLED) && BLE_ENABLED && !defined(CORE_SCOPE_HOST_TEST)
    (void)ble_studio_link_attach(ble_attach);
#endif
}

/* ---- API ---- */

int core_control_add(uint8_t id, core_control_kind_t kind, const char *name, int32_t min,
                     int32_t max, int32_t step, int32_t value)
{
    core_control_init();
    if (!name || (unsigned)kind > CORE_CONTROL_SLIDER || find(id)) return -1;
    if (s_count >= CORE_CONTROL_MAX) return -1;
    if (kind == CORE_CONTROL_SLIDER && (step <= 0 || min == max)) return -1;
    uint16_t len = (uint16_t)(s_payload + CTL_FIXED + name_len(name));
    /* The announcement must fit the payload field and, whole, the scope's
     * staging (6 bytes of framing around it), or it is never sent. */
    if (len > CTL_MAX_PAYLOAD || len + 6u > CORE_SCOPE_TX_BYTES) return -1;

    ctl_t *c = &s_ctl[s_count];
    memset(c, 0, sizeof *c);
    c->id = id;
    c->kind = (uint8_t)kind;
    c->name = name;
    c->min = min;
    c->max = max;
    c->step = step > 0 ? step : 1;
    c->start = legal(c, value);
    c->value = c->start;
    s_count++;
    s_payload = len;
    relayout();
    return 0;
}

int core_control_button(uint8_t id, const char *name)
{
    return core_control_add(id, CORE_CONTROL_BUTTON, name, 0, 1, 1, 0);
}

int core_control_toggle(uint8_t id, const char *name, int32_t on)
{
    return core_control_add(id, CORE_CONTROL_TOGGLE, name, 0, 1, 1, on ? 1 : 0);
}

int core_control_slider(uint8_t id, const char *name, int32_t min, int32_t max, int32_t step,
                        int32_t value)
{
    return core_control_add(id, CORE_CONTROL_SLIDER, name, min, max, step, value);
}

int32_t core_control_value(uint8_t id)
{
    const ctl_t *c = find(id);
    return c ? c->value : 0;
}

int core_control_changed(uint8_t id)
{
    ctl_t *c = find(id);
    if (!c || !c->changed) return 0;
    c->changed = 0;
    return 1;
}

void core_control_set(uint8_t id, int32_t value)
{
    ctl_t *c = find(id);
    if (!c) return;
    int32_t v = legal(c, value);
    if (v == c->value) return;
    c->value = v;
    c->report = 1;
}

void core_control_on_change(core_control_cb_t cb) { s_cb = cb; }

#endif /* CORE_CONTROL_ENABLED && CORE_SCOPE_ENABLED */
