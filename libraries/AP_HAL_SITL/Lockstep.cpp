/*
  Lockstep tick socket implementation.
 */
#include "Lockstep.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && !defined(HAL_BUILD_AP_PERIPH)

#include <stdlib.h>
#include <stdio.h>
#include <string.h>

namespace HALSITL {

Lockstep::Lockstep()
{
}

bool Lockstep::init(uint8_t instance)
{
    if (getenv("SIM_LOCKSTEP") == nullptr) {
        return false;
    }
    _instance = instance;
    const uint16_t port = BASE_PORT + uint16_t(instance) * 10;
    _sock.set_blocking(true);
    if (!_sock.bind("127.0.0.1", port)) {
        ::fprintf(stderr, "Lockstep: failed to bind UDP %u\n", (unsigned)port);
        ::exit(1);
    }
    _enabled = true;

    // Frame-0 engage: on a first boot, come up ALREADY ENGAGED so the
    // very first physics frame blocks on Python's tick. This eliminates
    // the pre-engage free-run boot window (a wall-clock-dependent number
    // of frames, each consuming rand() for sensor noise) that made the
    // sim state at engage differ run-to-run. A post-execv REBOOT skips
    // this (SIM_LOCKSTEP_REBOOTED marker set by the parent): the Python
    // reboot handshake reads STAT_RESET/STAT_BOOTCNT on the wall clock
    // and needs a free-running SITL, so a rebooted process free-runs and
    // is re-engaged mid-run via ENGAGE, exactly as before.
    if (getenv("SIM_LOCKSTEP_REBOOTED") == nullptr) {
        _engaged = true;
        _just_engaged = true;  // reseed RNG on frame 0 (see SITL_State)
        ::printf("Lockstep: enabled, engaged from frame 0, "
                 "listening on UDP 127.0.0.1:%u\n", (unsigned)port);
    } else {
        ::printf("Lockstep: enabled (post-reboot free-run), "
                 "listening on UDP 127.0.0.1:%u\n", (unsigned)port);
    }
    return true;
}

uint32_t Lockstep::handle_packet(uint32_t magic, uint32_t advance_us)
{
    _have_peer = true;
    switch (magic) {
    case TICK_MAGIC:
        return advance_us;
    case ENGAGE_MAGIC:
        if (!_engaged) {
            _engaged = true;
            _just_engaged = true;
            ::printf("Lockstep: engaged by Python (instance %u)\n",
                     (unsigned)_instance);
        }
        return 0;
    case DISENGAGE_MAGIC:
        if (_engaged) {
            _engaged = false;
            ::printf("Lockstep: disengaged by Python (instance %u)\n",
                     (unsigned)_instance);
        }
        return 0;
    default:
        ::fprintf(stderr, "Lockstep: bad magic 0x%08x\n", (unsigned)magic);
        return 0;
    }
}

uint32_t Lockstep::per_frame_pump(void)
{
    _ticked_this_frame = false;
    if (!_enabled) {
        return 0;
    }

    struct __attribute__((packed)) {
        uint32_t magic;
        uint32_t advance_us;
    } pkt {};

    if (_engaged) {
        // Engaged: block until Python sends a TICK. Long wall-safety
        // (5 minutes) so a wedged Python eventually exits SITL but
        // a healthy run never trips it.
        constexpr uint32_t WALL_TIMEOUT_MS = 5 * 60 * 1000;
        // Drain any non-TICK packets first so we always return on a
        // real tick boundary (e.g. a stray ENGAGE arriving during
        // engaged mode just gets logged & swallowed).
        for (;;) {
            const ssize_t n = _sock.recv(&pkt, sizeof(pkt), WALL_TIMEOUT_MS);
            if (n != (ssize_t)sizeof(pkt)) {
                ::fprintf(stderr, "Lockstep: bad tick (n=%zd)\n", (long)n);
                return 0;
            }
            if (pkt.magic == HELLO_MAGIC) {
                // Readiness probe during the boot handshake. Reply and
                // keep waiting for the real advance signal — a HELLO
                // must NOT advance a frame, so the tick/ack ratio stays
                // exactly 1:1 from frame 0.
                _have_peer = true;
                send_hello_ack();
                continue;
            }
            const uint32_t advance = handle_packet(pkt.magic, pkt.advance_us);
            if (pkt.magic == TICK_MAGIC) {
                _ticked_this_frame = true;
                return advance;
            }
            // Non-TICK (ENGAGE, DISENGAGE) — keep waiting for the real
            // advance signal. DISENGAGE flips us out, returning 0
            // here causes the caller to bail this frame and re-enter
            // per_frame_pump in the not-engaged branch next time.
            if (!_engaged) {
                return 0;
            }
        }
    }

    // Not engaged: drain any pending packets non-blockingly. Each
    // non-blocking read uses a 0 ms timeout — pollin returns immediately
    // either way. This keeps SITL free-running during setup() while
    // still detecting an ENGAGE if Python just sent one.
    for (int i = 0; i < 16; i++) {
        const ssize_t n = _sock.recv(&pkt, sizeof(pkt), 0);
        if (n != (ssize_t)sizeof(pkt)) {
            break;
        }
        if (pkt.magic == HELLO_MAGIC) {
            // HELLO while free-running (e.g. a probe that arrived before
            // an ENGAGE): acknowledge readiness. Do not engage here — the
            // ENGAGE packet is what flips modes; HELLO is purely a "are
            // you bound and looping?" reply used by the boot handshake.
            _have_peer = true;
            send_hello_ack();
            continue;
        }
        handle_packet(pkt.magic, pkt.advance_us);
        if (_engaged) {
            // We just engaged. Subsequent frames will block. For THIS
            // frame, return 0 so SITL runs normally; the next frame
            // will hit the engaged-blocking branch. CRITICALLY, do not
            // ack this frame — Python's first tick has not been sent
            // yet, and an ack here would throw the 1-tick-per-ack
            // ratio off-by-one for the rest of the run.
            return 0;
        }
    }
    return 0;
}

void Lockstep::send_ack(uint64_t sim_time_us)
{
    if (!_enabled || !_engaged || !_have_peer || !_ticked_this_frame) {
        return;
    }
    struct __attribute__((packed)) {
        uint32_t magic;
        uint32_t reserved;
        uint64_t sim_time_us;
    } pkt {};
    pkt.magic = ACK_MAGIC;
    pkt.reserved = 0;
    pkt.sim_time_us = sim_time_us;

    const char *ip = nullptr;
    uint16_t port = 0;
    _sock.last_recv_address(ip, port);
    if (ip == nullptr || port == 0) {
        return;
    }
    _sock.sendto(&pkt, sizeof(pkt), ip, port);
}

void Lockstep::send_hello_ack(void)
{
    struct __attribute__((packed)) {
        uint32_t magic;
        uint32_t reserved;
        uint64_t sim_time_us;
    } pkt {};
    pkt.magic = HELLO_ACK_MAGIC;
    // Report our engaged state so Python can confirm it's talking to a
    // frame-0-blocked SITL (engaged) vs a free-running one, and adapt.
    pkt.reserved = _engaged ? 1u : 0u;
    pkt.sim_time_us = 0;  // no frame has run yet at boot handshake time

    const char *ip = nullptr;
    uint16_t port = 0;
    _sock.last_recv_address(ip, port);
    if (ip == nullptr || port == 0) {
        return;
    }
    _sock.sendto(&pkt, sizeof(pkt), ip, port);
}

} // namespace HALSITL

#endif // SITL && !PERIPH
