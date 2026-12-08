/**
 * core_scope_frames.h — other SDK modules' frames on the Scope link
 * (SDK-internal; not an application API)
 *
 * core_control sends its frames through core_scope rather than to the link
 * itself, so they share the scope's framing, its one `seq` counter and its
 * staging: a control frame can never land in the middle of a scope frame, and
 * a host counts no loss for it. See docs/scope-protocol.md.
 */
#ifndef CORE_SCOPE_FRAMES_H
#define CORE_SCOPE_FRAMES_H

#include <stdint.h>

/**
 * Run `service` from every core_scope_pump() while a host listens, after the
 * scope's schema and before its samples. `fresh` is 1 on the first pump of a
 * session (a host just arrived): the moment to announce. One service; a
 * second replaces it. Pumping then runs even with no channels registered.
 */
void core_scope_attach_extra_(void (*service)(uint32_t now, int fresh));

/**
 * Stage one frame of `type` with `len` payload bytes. Main loop only (the
 * same context as core_scope_pump()).
 * @return 0, or -1 when no host listens or staging has no room right now.
 */
int core_scope_stage_frame_(uint8_t type, const uint8_t *payload, uint8_t len);

/** The wire CRC-8 (poly 0x07, init `crc`), for checking a received frame. */
uint8_t core_scope_crc8_(uint8_t crc, const uint8_t *p, uint16_t n);

#endif /* CORE_SCOPE_FRAMES_H */
