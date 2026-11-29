/*
  Lockstep tick socket for the autotest framework.

  When SIM_LOCKSTEP=1 is set in the environment, the SITL physics loop
  blocks each frame until the test driver sends a tick packet specifying
  how many microseconds of sim time to advance. After running the frame
  it sends an ack with the new sim_time. This makes the simulated world
  fully driven by the test driver — wall-clock cannot influence outcomes.

  Protocol (little-endian, native uint32/uint64):
    Python -> SITL  : [uint32 magic = 0x57AFE51C][uint32 advance_us]
                       optionally followed by in-band inputs:
                       [uint16 rc_count][uint16 serial0_len]
                       [uint16 rc[16]][uint8 serial0[serial0_len]]
    SITL   -> Python: [uint32 magic = 0x57AFEAC1][uint32 reserved]
                       followed by [uint64 sim_time_us]
                       and, to a driver that sends in-band ticks,
                       [uint16 serial0_len][uint16 reserved]
                       [uint8 serial0[serial0_len]]

  In-band output: to such a driver SITL sends SERIAL0's output inside the
  ack instead of on the TCP link (same reason, the other way round), so
  everything the vehicle wrote up to the end of a frame reaches the
  driver with that frame's ack.

  In-band inputs: the driver's RC channel values (rc_count of the 16
  slots valid, 0 = none) and the MAVLink bytes it would otherwise have
  written to SERIAL0's TCP link. Sent separately, those inputs and the
  tick are not always delivered in the order they were sent, so the
  frame an input landed on depended on the host; carried in the tick,
  it lands on this frame. SITL hands the RC values to the UDP RC backend
  in place of its socket, and puts the bytes in SERIAL0's read buffer.

  Boot handshake (frame-0 determinism):
    When SIM_LOCKSTEP is set and SIM_LOCKSTEP_REBOOTED is NOT (i.e. this
    is the first boot, not a post-execv reboot), SITL comes up ALREADY
    ENGAGED and blocks on the very first physics frame. This closes the
    pre-engage free-run boot window that used to advance a wall-clock-
    dependent number of frames (and rand() calls) before Python took
    over — the root cause of run-to-run boot-state divergence. Python
    must therefore drive SITL through boot with ticks. To learn that
    SITL is bound and sitting on frame 0 (so it can start ticking
    without racing the socket bind), Python sends HELLO packets and
    waits for a HELLO_ACK — a no-frame-advance readiness reply:
    Python -> SITL  : [uint32 magic = 0x57AFE10F][uint32 reserved]
    SITL   -> Python: [uint32 magic = 0x57AFE1AC][uint32 reserved]
                       followed by [uint64 sim_time_us]

  Port: 5790 + instance*10 (SITL bind), Python sends from any local port.
 */
#pragma once

#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && !defined(HAL_BUILD_AP_PERIPH)

#include <AP_HAL/utility/Socket_native.h>
#include <stdint.h>

namespace HALSITL {

class Lockstep {
public:
    static constexpr uint32_t TICK_MAGIC   = 0x57AFE51CUL; // "SAFESIC"
    static constexpr uint32_t ACK_MAGIC    = 0x57AFEAC1UL; // "SAFEACK1"
    static constexpr uint32_t ENGAGE_MAGIC = 0x57AFE2A6UL; // "SAFE-ENGAGE"
    static constexpr uint32_t DISENGAGE_MAGIC = 0x57AFED15UL;
    static constexpr uint32_t HELLO_MAGIC     = 0x57AFE10FUL; // "SAFE-HELLO"
    static constexpr uint32_t HELLO_ACK_MAGIC = 0x57AFE1ACUL; // "SAFE-HELLO-ACK"
    static constexpr uint16_t BASE_PORT    = 5790;

    Lockstep();

    // Read SIM_LOCKSTEP env, bind socket. Safe to call before MAVLink starts.
    // Returns true if lock-step was enabled.
    bool init(uint8_t instance);

    // True when SIM_LOCKSTEP env var was set; the socket is bound.
    bool enabled(void) const { return _enabled; }

    // True once lock-step is driving frame advancement. On a first boot
    // (SIM_LOCKSTEP set, SIM_LOCKSTEP_REBOOTED unset) this is true from
    // init() so SITL blocks on frame 0 — no free-run boot window. On a
    // post-reboot execv it starts false: the reboot handshake in the
    // Python framework is wall-clock-based (it reads STAT_RESET/
    // STAT_BOOTCNT with timeout_in_wallclock), which needs a free-
    // running SITL, so a rebooted process free-runs until Python sends
    // an ENGAGE mid-run (the proven pre-existing path).
    bool engaged(void) const { return _engaged; }

    // Returns true exactly once after each ENGAGE transition, so the
    // caller can re-seed the sim RNG at the deterministic engage point.
    // The pre-engage free-run boot window consumes a wall-clock-
    // dependent number of rand() calls; without this re-seed the RNG
    // state at engage varies run-to-run and defeats SIM_RNG_SEED.
    bool consume_just_engaged(void) {
        const bool v = _just_engaged;
        _just_engaged = false;
        return v;
    }

    // Per-frame entry. If engaged, blocks until Python sends a TICK and
    // returns the advance_us requested. If not engaged, drains any
    // pending packets non-blockingly (catches an ENGAGE if Python just
    // sent one) and returns immediately so SITL keeps running. Returns
    // 0 when SITL should bail this frame (shutdown / corrupt packet).
    uint32_t per_frame_pump(void);

    // Send the ack packet. Must be called after stop_clock(). No-op
    // unless the most recent per_frame_pump() returned because of a
    // TICK — a physics frame driven by ENGAGE/DISENGAGE processing
    // must NOT be acked, otherwise Python and SITL go 1-ahead on the
    // tick/ack ratio and Python's socket buffer grows monotonically
    // with stale acks.
    // serial0/serial0_len: SERIAL0 output to carry in the ack (see
    // inband_peer()); at most MAX_ACK_SERIAL0 bytes.
    void send_ack(uint64_t sim_time_us, const uint8_t *serial0, uint16_t serial0_len);
    static constexpr uint16_t MAX_ACK_SERIAL0 = 60000;

    // True once the driver has sent an in-band tick: it then takes
    // SERIAL0 output in the acks rather than on the TCP link.
    bool inband_peer(void) const { return _inband_peer; }

    // True when the latest per_frame_pump() returned on a TICK.
    bool ticked_this_frame(void) const { return _ticked_this_frame; }

    // In-band inputs of the latest TICK (see the protocol above). Valid
    // until the next per_frame_pump().
    uint8_t rc_count(void) const { return _rc_count; }
    const uint16_t *rc_values(void) const { return _rc; }
    const uint8_t *serial0_bytes(uint16_t &len) const {
        len = _serial0_len;
        return &_rxbuf[TICK_INBAND_HEADER_LEN];
    }

private:
    bool _enabled = false;
    bool _engaged = false;
    bool _just_engaged = false;
    bool _ticked_this_frame = false;

    // a TICK with in-band inputs: 8-byte header, rc_count, serial0_len,
    // rc[16], then the SERIAL0 bytes
    static constexpr uint16_t TICK_INBAND_HEADER_LEN = 8 + 2 + 2 + 16 * 2;
    uint8_t _rxbuf[65536];
    uint16_t _rc[16];
    uint8_t _rc_count = 0;
    bool _inband_peer = false;
    uint8_t _ackbuf[20 + MAX_ACK_SERIAL0];
    uint16_t _serial0_len = 0;

    // Receive one packet into _rxbuf, waiting up to timeout_ms. Returns
    // false on a timeout, a short or malformed packet. A TICK's in-band
    // inputs are parsed into _rc/_rc_count/_serial0_len.
    bool receive_packet(uint32_t timeout_ms, uint32_t &magic, uint32_t &advance_us);
    SocketAPM_native _sock { true /*datagram*/ };
    uint8_t _instance = 0;
    bool _have_peer = false;

    // Process a single received packet, updating state. Returns the
    // advance_us if it was a TICK, 0 otherwise.
    uint32_t handle_packet(uint32_t magic, uint32_t advance_us);

    // Reply to a HELLO probe: a readiness ACK that advances NO frame,
    // so Python can confirm SITL is bound and sitting on a frame
    // boundary before it commits to strict 1:1 ticking. Sent to the
    // most recent recv address.
    void send_hello_ack(void);
};

} // namespace HALSITL

#endif // SITL && !PERIPH
