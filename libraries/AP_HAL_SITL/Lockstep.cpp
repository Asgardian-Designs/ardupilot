/*
  Lockstep tick socket implementation.
 */
#include "Lockstep.h"
#include "Scheduler.h"

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && !defined(HAL_BUILD_AP_PERIPH)

#include <stdlib.h>
#include <errno.h>
#include <sys/socket.h>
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
    // an ack carries up to MAX_ACK_SERIAL0 bytes of SERIAL0 output and a
    // tick as much input. macOS caps a UDP datagram at the socket's send
    // buffer, 9216 bytes by default (net.inet.udp.maxdgram), so larger
    // acks failed there and the driver waited on them
    const int bufsize = 256 * 1024;
    const int fd = _sock.get_read_fd();
    if (setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &bufsize, sizeof(bufsize)) != 0 ||
        setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &bufsize, sizeof(bufsize)) != 0) {
        ::fprintf(stderr, "Lockstep: could not size the tick socket's buffers: %s\n", strerror(errno));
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

bool Lockstep::receive_packet(uint32_t timeout_ms, uint32_t &magic, uint32_t &advance_us)
{
    // wait in slices: a SIGTERM that comes while a frame runs interrupts no
    // wait, and a stopped driver sends no tick to end the next one, so the
    // request to exit is looked for between slices
    constexpr uint32_t SLICE_MS = 100;
    uint32_t waited_ms = 0;
    ssize_t n;
    do {
        const uint32_t slice_ms = timeout_ms - waited_ms < SLICE_MS ? timeout_ms - waited_ms : SLICE_MS;
        n = _sock.recv(_rxbuf, sizeof(_rxbuf), slice_ms);
        waited_ms += slice_ms;
    } while (n < 0 && waited_ms < timeout_ms && !HALSITL::Scheduler::_should_exit);
    if (n < 8) {
        return false;
    }
    memcpy(&magic, &_rxbuf[0], 4);
    memcpy(&advance_us, &_rxbuf[4], 4);
    if (magic != TICK_MAGIC) {
        return n == 8;
    }
    _rc_count = 0;
    _serial0_len = 0;
    if (n == 8) {
        return true;
    }
    if (n < TICK_INBAND_HEADER_LEN) {
        ::fprintf(stderr, "Lockstep: short tick (n=%zd)\n", (long)n);
        return false;
    }
    uint16_t rc_count, serial0_len;
    memcpy(&rc_count, &_rxbuf[8], 2);
    memcpy(&serial0_len, &_rxbuf[10], 2);
    if (rc_count > 16 || TICK_INBAND_HEADER_LEN + serial0_len != n) {
        ::fprintf(stderr, "Lockstep: malformed tick (n=%zd rc=%u len=%u)\n",
                  (long)n, (unsigned)rc_count, (unsigned)serial0_len);
        return false;
    }
    memcpy(_rc, &_rxbuf[12], sizeof(_rc));
    _rc_count = rc_count;
    _serial0_len = serial0_len;
    _inband_peer = true;
    return true;
}

uint32_t Lockstep::per_frame_pump(void)
{
    _ticked_this_frame = false;
    if (!_enabled) {
        return 0;
    }

    uint32_t magic = 0;
    uint32_t advance_us = 0;

    if (_engaged) {
        // Engaged: block until Python sends a TICK. Long wall-safety
        // (5 minutes) so a wedged Python eventually exits SITL but
        // a healthy run never trips it.
        constexpr uint32_t WALL_TIMEOUT_MS = 5 * 60 * 1000;
        // Drain any non-TICK packets first so we always return on a
        // real tick boundary (e.g. a stray ENGAGE arriving during
        // engaged mode just gets logged & swallowed).
        for (;;) {
            if (!receive_packet(WALL_TIMEOUT_MS, magic, advance_us)) {
                if (HALSITL::Scheduler::_should_exit) {
                    // SIGTERM/SIGINT interrupted the wait: stop at the
                    // frame the driver reached rather than run another
                    // one, so the run ends at the same frame every time
                    ::fprintf(stderr, "Exitting\n");
                    exit(0);
                }
                ::fprintf(stderr, "Lockstep: bad or missing tick\n");
                return 0;
            }
            if (magic == HELLO_MAGIC) {
                // Readiness probe during the boot handshake. Reply and
                // keep waiting for the real advance signal — a HELLO
                // must NOT advance a frame, so the tick/ack ratio stays
                // exactly 1:1 from frame 0.
                _have_peer = true;
                send_hello_ack();
                continue;
            }
            const uint32_t advance = handle_packet(magic, advance_us);
            if (magic == TICK_MAGIC) {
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
        if (!receive_packet(0, magic, advance_us)) {
            break;
        }
        if (magic == HELLO_MAGIC) {
            // HELLO while free-running (e.g. a probe that arrived before
            // an ENGAGE): acknowledge readiness. Do not engage here — the
            // ENGAGE packet is what flips modes; HELLO is purely a "are
            // you bound and looping?" reply used by the boot handshake.
            _have_peer = true;
            send_hello_ack();
            continue;
        }
        handle_packet(magic, advance_us);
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

void Lockstep::send_ack(uint64_t sim_time_us, const uint8_t *serial0, uint16_t serial0_len)
{
    if (!_enabled || !_engaged || !_have_peer || !_ticked_this_frame) {
        return;
    }
    const uint32_t magic = ACK_MAGIC;
    const uint32_t reserved = 0;
    memcpy(&_ackbuf[0], &magic, 4);
    memcpy(&_ackbuf[4], &reserved, 4);
    memcpy(&_ackbuf[8], &sim_time_us, 8);
    size_t len = 16;
    if (_inband_peer) {
        if (serial0_len > MAX_ACK_SERIAL0) {
            serial0_len = MAX_ACK_SERIAL0;
        }
        const uint16_t pad = 0;
        memcpy(&_ackbuf[16], &serial0_len, 2);
        memcpy(&_ackbuf[18], &pad, 2);
        if (serial0_len > 0) {
            memcpy(&_ackbuf[20], serial0, serial0_len);
        }
        len = 20 + serial0_len;
    }

    const char *ip = nullptr;
    uint16_t port = 0;
    _sock.last_recv_address(ip, port);
    if (ip == nullptr || port == 0) {
        return;
    }
    _sock.sendto(_ackbuf, len, ip, port);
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
