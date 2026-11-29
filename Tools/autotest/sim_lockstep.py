"""Lock-step controller for the SITL <-> Python autotest protocol.

When SITL is launched with SIM_LOCKSTEP=1, its physics loop blocks each
frame until the test driver sends a tick packet. After running one frame
SITL sends an ack containing the new sim_time. Python uses this primitive
to advance sim time deterministically, replacing wall-clock-bounded waits.

Wire protocol (little-endian):
  Python -> SITL : <I I H H 16H> + bytes
                              magic=0x57AFE51C, advance_us, rc_count,
                              serial0_len, rc[16], SERIAL0 bytes
  SITL -> Python : <I I Q H H> + bytes
                              magic=0x57AFEAC1, reserved=0, sim_time_us,
                              serial0_len, reserved, SERIAL0 bytes
(SITL also accepts the plain 8-byte <I I> tick, and answers it with the
plain 16-byte <I I Q> ack.)

In-band inputs: while engaged, the tick carries the RC channel values
(rc_count of the 16 valid) and the MAVLink bytes queued for SERIAL0,
instead of their going out on the RC UDP socket and the SERIAL0 TCP
link. Separate sockets are not always delivered in send order, so an
input could land a frame early or late depending on the host; inside
the tick it lands on that tick's frame. The same holds the other way:
SITL sends SERIAL0's output inside the ack, and while engaged the
framework reads its MAVLink from inband_rx instead of the TCP link.

Port assignment matches SIM_Ship.cpp's instance offset convention:
  SITL bind   : 127.0.0.1:5790 + instance*10
  Python bind : 127.0.0.1:5791 + instance*10  (one above)
"""

import os
import select
import socket
import struct
import time

# A tick with in-band inputs: magic, advance_us, rc_count, serial0_len,
# rc[16], then serial0_len bytes. SERIAL0 bytes beyond MAX_INBAND_BYTES
# wait for the following tick.
TICK_INBAND = struct.Struct("<IIHH16H")
MAX_INBAND_BYTES = 60000


TICK_MAGIC = 0x57AFE51C
ACK_MAGIC = 0x57AFEAC1
ENGAGE_MAGIC = 0x57AFE2A6
DISENGAGE_MAGIC = 0x57AFED15
HELLO_MAGIC = 0x57AFE10F
HELLO_ACK_MAGIC = 0x57AFE1AC
SITL_BASE_PORT = 5790
PY_BASE_PORT = 5791

# SITL plane runs at 400 Hz, so one frame = 2500 us. This is the
# fundamental tick granularity. To advance more sim time, send more
# ticks — never ask SITL to advance by a fraction of a frame.
DEFAULT_TICK_US = 2500


class LockstepController:
    """Owns the UDP tick socket and tracks current sim_time_us.

    The autotest framework should construct one of these per test.
    The SimController is INERT until ``enabled`` is set - instantiation
    binds the socket but does not affect SITL behavior. SITL only blocks
    on a tick if it was launched with SIM_LOCKSTEP=1; without that env
    var, sending ticks is harmless and the framework runs in legacy mode.
    """

    def __init__(self, instance: int, enabled: bool,
                 wall_safety_s: float = 30.0):
        """Construct the lockstep controller.

        ``wall_safety_s`` caps how long a single ack-wait will block
        on the wall clock. Steady-state SITL replies in microseconds,
        but the very first frame after process spawn can take seconds
        of wall time because ArduPilot's setup() does a lot of pure-CPU
        work (EKF init, parameter loading, sensor init) before it ever
        enters a wait_clock that triggers the physics loop. 30 wall-
        seconds rides out a worst-case startup on a heavily loaded
        host while still letting the framework's reboot-detection
        loop reach its 30-sim-second timeout if SITL truly died.
        """
        self.instance = instance
        self.enabled = enabled
        self.wall_safety_s = wall_safety_s
        self.sim_time_us = 0
        # Total sim microseconds driven by ticks over this whole session
        # (monotonic across reboots, unlike sim_time_us which resets when
        # a new SITL process boots). Used for the per-test "sim elapsed"
        # timing summary.
        self.total_sim_us = 0
        # Wall time between acks: the longest stretch since
        # ``stall_reset()`` in which the sim made no progress, and when
        # the last ack arrived. Under lock-step the sim moves only when
        # the framework steps it, so a long stretch means the framework
        # was busy or blocked elsewhere
        self.last_ack_wall = None
        self.max_stall_s = 0.0
        # ``engaged`` gates the tick-driven paths. On a first boot the
        # framework flips it on via ``boot_handshake()`` — SITL comes up
        # engaged from frame 0, so we tick it through boot deterministically.
        # On a restart/reboot SITL free-runs and ``engage()`` flips this on
        # mid-run once a heartbeat proves SITL is back in its main loop.
        self.engaged = False
        # Optional callable invoked once per tick, BEFORE the tick is
        # sent, while engaged. The autotest framework registers its RC
        # pusher here so RC input lands in SITL's socket buffer while
        # SITL is still blocked on the tick — giving every RC change a
        # deterministic frame alignment regardless of host load. (The
        # legacy wall-clock RC thread stands down while engaged.)
        self.rc_push_hook = None
        # Optional callable invoked once per tick, BEFORE the tick is sent,
        # while engaged — parallel to rc_push_hook. The framework registers
        # a flush that drains its queue of outgoing MAVLink messages onto
        # the TCP link here, so each command lands in SITL's kernel receive
        # buffer while SITL is still blocked on the tick. That gives every
        # command a deterministic frame (SITL reads MAVLink and RC in the
        # same sim-time-gated _run_io_procs), independent of host load.
        self.mav_flush_hook = None
        # Optional callables for SITL's console output: the first returns
        # the file descriptors it arrives on, the second reads what is
        # waiting there and returns whether it read anything. SITL blocks
        # when its console fills, so an ack never comes while that
        # output goes unread; waiting for an ack drains it.
        self.output_fds_hook = None
        self.output_drain_hook = None
        # In-band inputs for the next tick (see the module docstring):
        # the framework's RC push sets inband_rc to the 16 channel values,
        # and its MAVLink flush appends the encoded bytes to inband_serial0.
        self.inband_rc = None
        self.inband_serial0 = bytearray()
        # SERIAL0 output that came with acks, for the framework to read
        self.inband_rx = bytearray()
        self.inband_output = False
        self._sock = None
        if enabled:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            # Bind an EPHEMERAL port rather than PY_BASE_PORT + instance*10.
            # SITL replies to whatever address a tick arrived from (its
            # send_ack uses last_recv_address), so the Python side never
            # needs a well-known port. A fixed Python bind at 5791+N*10 is
            # congruent mod 10 with SITL's rcin bind at 5501+N*10 (they
            # differ by 290), so at >=30 concurrent instances instance k's 5791
            # collided with instance k+29's rcin 5501 -> EADDRINUSE. An ephemeral
            # port (OS-assigned, high range) removes that collision entirely,
            # letting concurrency scale to SITL's -I instance cap (255).
            self._sock.bind(("127.0.0.1", 0))
            # room for the largest tick and ack (MAX_INBAND_BYTES of
            # serial data each way); macOS caps a datagram at the send
            # buffer, 9216 bytes by default
            for opt in (socket.SO_SNDBUF, socket.SO_RCVBUF):
                self._sock.setsockopt(socket.SOL_SOCKET, opt, 256 * 1024)
            self._sitl_addr = ("127.0.0.1", SITL_BASE_PORT + instance * 10)

    @classmethod
    def from_env(cls, instance: int = 0) -> "LockstepController":
        """Construct from SIM_LOCKSTEP / SIM_LOCKSTEP_INSTANCE env vars.

        A runner of tests side by side gives each its own SITL instance
        number (-I N) and exports SIM_LOCKSTEP_INSTANCE=N so the Python
        side targets the correct UDP port. Falls back to ``instance``
        argument when the env var is unset (single-instance dev usage).
        """
        env_instance = os.environ.get("SIM_LOCKSTEP_INSTANCE")
        if env_instance is not None:
            instance = int(env_instance)
        return cls(instance, enabled=bool(os.environ.get("SIM_LOCKSTEP")))

    def close(self) -> None:
        if self._sock is not None:
            self._sock.close()
            self._sock = None

    def engage(self) -> None:
        """Switch from passive (wall-clock fall-through) to active
        lockstep. Send the ENGAGE packet so SITL switches into
        blocking-on-tick mode for subsequent frames. Call this once
        SITL is known to be in its main loop - i.e. after the first
        heartbeat from the autopilot has been observed.
        """
        if self.enabled and not self.engaged:
            self._drain_socket()
            pkt = struct.pack("<II", ENGAGE_MAGIC, 0)
            self._sock.sendto(pkt, self._sitl_addr)
            self.engaged = True

    def boot_handshake(self, wall_timeout_s: float = 45.0,
                       probe_interval_s: float = 0.15) -> bool:
        """Handshake with a SITL that booted ENGAGED (frame-0 lockstep).

        On a first boot SITL comes up already engaged and blocks on the
        very first physics frame, so it emits nothing until we tick it.
        Before we can tick safely we must know SITL is bound and sitting
        on a frame boundary - otherwise our first tick could be dropped
        pre-bind (desyncing the 1:1 tick/ack ratio). We learn that by
        sending HELLO probes until SITL answers HELLO_ACK, a reply that
        advances NO frame. Only then do we flip ``engaged`` on and hand
        the rest of boot to the tick-driven paths.

        HELLO is idempotent (SITL just replies; no frame runs), so we
        retry it freely: early probes sent before SITL binds its socket
        are simply dropped, and the first one to land after bind, once
        SITL reaches frame 0, gets answered. Returns True if SITL
        reports itself engaged (the normal first-boot case), False if it
        reports free-run (caller should use the wall-clock boot path).
        Raises TimeoutError if SITL never answers - it failed to boot.
        """
        if not self.enabled:
            return False
        self._drain_socket()
        hello = struct.pack("<II", HELLO_MAGIC, 0)
        deadline = time.time() + wall_timeout_s
        self._sock.settimeout(probe_interval_s)
        while time.time() < deadline:
            try:
                self._sock.sendto(hello, self._sitl_addr)
            except OSError:
                pass
            try:
                data, _addr = self._sock.recvfrom(16)
            except (socket.timeout, TimeoutError):
                continue
            except (ConnectionRefusedError, OSError):
                # SITL socket not up yet (ICMP unreachable) — keep probing.
                continue
            if len(data) < 8:
                continue
            magic, engaged_flag = struct.unpack("<II", data[:8])
            if magic != HELLO_ACK_MAGIC:
                # Could be a stale ack from a prior run; ignore.
                continue
            # Clear any extra HELLO_ACKs SITL sent for buffered probes so
            # they don't get mistaken for a tick ack on the first step.
            self._drain_socket()
            if engaged_flag:
                self.engaged = True
            return bool(engaged_flag)
        raise TimeoutError(
            "lockstep boot handshake: no HELLO_ACK from SITL within %.0fs"
            % wall_timeout_s)

    def disengage(self) -> None:
        """Stop ticking. Send a DISENGAGE so SITL stops blocking on
        ticks (so SITL can run free during e.g. its own reboot
        re-exec). Re-engage once SITL is back.
        """
        if self.enabled and self.engaged:
            try:
                pkt = struct.pack("<II", DISENGAGE_MAGIC, 0)
                self._sock.sendto(pkt, self._sitl_addr)
            except OSError:
                pass
            self.engaged = False
            self._drain_socket()

    def forget_engaged(self) -> None:
        """The SITL process is being stopped: stop ticking it without
        telling it, so it stays blocked on its next tick until it is
        gone."""
        self.engaged = False
        self._drain_socket()

    def _drain_socket(self) -> None:
        """Pull any queued packets off our recv socket so we don't
        confuse a stale ack with a fresh one on the next round-trip."""
        if self._sock is None:
            return
        self._sock.setblocking(False)
        try:
            while True:
                self._sock.recvfrom(64)
        except (BlockingIOError, OSError):
            pass
        self._sock.setblocking(True)

    # -- Single tick -------------------------------------------------------

    def _send_tick(self, advance_us: int) -> None:
        rc = self.inband_rc
        chunk = bytes(self.inband_serial0[:MAX_INBAND_BYTES])
        del self.inband_serial0[:len(chunk)]
        rc_values = [int(v) & 0xFFFF for v in rc][:16] if rc is not None else []
        rc_values += [0] * (16 - len(rc_values))
        pkt = TICK_INBAND.pack(TICK_MAGIC, int(advance_us),
                               16 if rc is not None else 0, len(chunk),
                               *rc_values) + chunk
        self._sock.sendto(pkt, self._sitl_addr)

    def _wait_ack(self):
        """Wait for a single ack. Returns sim_time_us, or None if SITL
        did not ack within ``wall_safety_s``. None is the SITL-is-dead-
        or-rebooting signal - callers should fall through to a wall-
        clock recv path so the framework's reboot detection can run.
        """
        # Bound the TOTAL wait by wall_safety_s, but read in a loop so a
        # stray HELLO_ACK (left over from the boot handshake, or from a
        # buffered HELLO SITL answered just before the first tick) is
        # skipped rather than mistaken for a dead-SITL signal.
        deadline = time.time() + self.wall_safety_s
        output_fds = self.output_fds_hook() if self.output_fds_hook is not None else []
        while True:
            remaining = deadline - time.time()
            if remaining <= 0:
                return None
            if output_fds:
                # read SITL's console while waiting: a console that
                # fills (macOS's pty holds far less than Linux's) blocks
                # SITL before it can ack
                try:
                    ready, _, _ = select.select([self._sock] + output_fds, [], [], remaining)
                except (OSError, ValueError):
                    output_fds = []
                    continue
                if not ready:
                    return None
                if self._sock not in ready:
                    if not self.output_drain_hook():
                        # at end of file: the process has gone
                        output_fds = []
                    continue
            self._sock.settimeout(remaining)
            try:
                data, _addr = self._sock.recvfrom(65536)
            except (socket.timeout, TimeoutError):
                return None
            except ConnectionRefusedError:
                # ICMP port unreachable from a previous send — SITL has
                # exited or rebooted and our ack-destination port is
                # dead. Treat as "no ack" so the caller can fall back.
                return None
            except OSError:
                # Generic socket error (EBADF if socket closed mid-flight,
                # etc). Same fallback.
                return None
            if len(data) < 8:
                return None
            magic = struct.unpack("<I", data[:4])[0]
            if magic == HELLO_ACK_MAGIC:
                # Readiness reply that raced ahead of the tick ack. Not a
                # frame completion — keep waiting for the real ack.
                continue
            if magic != ACK_MAGIC or len(data) < 16:
                return None
            _magic, _reserved, sim_time_us = struct.unpack("<IIQ", data[:16])
            if len(data) >= 20:
                (serial0_len,) = struct.unpack("<H", data[16:18])
                self.inband_rx.extend(data[20:20 + serial0_len])
                self.inband_output = True
            return sim_time_us

    # -- Single tick (sync) -----------------------------------------------
    #
    # We deliberately DO NOT pipeline ticks. An earlier version sent N
    # ticks back-to-back and then drained N acks. That blew up the
    # kernel's UDP recv buffer: Python filled SITL's recv queue faster
    # than SITL could drain one-per-frame, so the kernel silently dropped
    # packets once the queue saturated. The missing acks stalled the
    # framework for 30s wall-time on the next recv_match.
    #
    # Sync mode (1 send, 1 recv) sustains ~300% realtime per instance
    # for a full-vehicle SITL on this host (EKF + controls + MAVLink),
    # which is faster than the old --speedup 100 free-running mode and
    # has zero drop risk. Measured on the build container, 2026-04-22.

    def step_one(self, advance_us: int = DEFAULT_TICK_US):
        """Send one tick, wait for ack. Returns new sim_time_us, or None
        if SITL did not ack (dead/rebooting)."""
        if not self.enabled:
            return self.sim_time_us
        if self.rc_push_hook is not None and self.engaged:
            self.rc_push_hook()
        if self.mav_flush_hook is not None and self.engaged:
            self.mav_flush_hook()
        self._send_tick(advance_us)
        t = self._wait_ack()
        if t is None:
            return None
        now = time.monotonic()
        if self.last_ack_wall is not None:
            self.max_stall_s = max(self.max_stall_s, now - self.last_ack_wall)
        self.last_ack_wall = now
        self.total_sim_us += advance_us
        self.sim_time_us = t
        return self.sim_time_us

    def stall_reset(self) -> None:
        """Start measuring the longest stretch without sim progress
        afresh, from now."""
        self.max_stall_s = 0.0
        self.last_ack_wall = time.monotonic()

    def stall_longest_s(self) -> float:
        """The longest stretch without sim progress since
        ``stall_reset()``, counting the one still open."""
        if self.last_ack_wall is None:
            return self.max_stall_s
        return max(self.max_stall_s, time.monotonic() - self.last_ack_wall)

    def advance(self, microseconds: int) -> int:
        """Advance sim by approximately N us. Returns new sim_time_us.

        Rounds down to a whole number of physics frames. Always advances
        at least one frame so callers can use ``advance(0)`` as
        ``step_one()``. Iterates sync ticks - see the note above on why
        pipelining is intentionally avoided.
        """
        if not self.enabled:
            return self.sim_time_us
        steps = max(1, microseconds // DEFAULT_TICK_US)
        for _ in range(steps):
            t = self.step_one()
            if t is None:
                return None
        return self.sim_time_us

    # -- Cooperative wait for a MAVLink message ---------------------------

    # Poll the mav buffer every POLL_EVERY ticks rather than after every
    # single one — recv_match is a non-trivial Python call, and for
    # waits of hundreds of sim-seconds the polling itself dominates.
    # 40 ticks ≈ 100ms sim-time; well under any protocol timeout we'd
    # care about, so overshoot-past-arrival is bounded to ~100ms sim.
    POLL_EVERY = 40

    def step_until_message(self, mav, msg_type, sim_us_budget: int,
                           condition=None, recv_kwargs=None):
        """Advance the sim, polling for a MAVLink message of
        ``msg_type`` as it runs. Returns the matching message or
        ``None`` if ``sim_us_budget`` of sim-time elapses without a
        match.

        Wall-clock has zero influence on the outcome: the loop terminates
        purely on the sim_time delta, even if SITL is severely
        CPU-starved. ``condition`` is an optional ``msg -> bool`` filter
        applied after type matching.

        ``msg_type`` may be ``None`` to accept any message type.
        ``recv_kwargs`` is forwarded to mav.recv_match (for things like
        the pymavlink ``condition=`` string) and merged with type/
        blocking semantics that lockstep manages itself.
        """
        if not self.enabled or not self.engaged:
            # Pre-engage path (SITL still booting through setup() pure-CPU
            # work) or lockstep disabled entirely. Defer to wall-clock
            # recv. SITL's UDP buffer drops ticks if we send into setup()
            # before SITL hits its first wait_clock — so don't tick yet.
            # The framework engages lockstep after the first heartbeat
            # confirms SITL has finished setup and is in the main loop.
            #
            # Use the original (un-monkey-patched) recv_match to avoid
            # recursing back through the wrapper that called us.
            #
            # Recv in SHORT slices, never one long blocking call: after a
            # pymavlink mavtcp auto-reconnect (SITL reboot) the mavfile's
            # cached ``fd`` goes stale (do_connect creates a new socket
            # without updating fd, at least on macOS), and recv_match's
            # internal ``select(timeout/2)`` then sleeps on the wrong fd
            # while data floods the real socket unread — a long timeout
            # turns that into a multi-second dead stall with TCP
            # backpressure on SITL. Short slices bound the damage to
            # ~50 ms per empty poll because each recv_msg() reads from
            # the CURRENT port object regardless of the stale fd.
            wall_timeout_s = max(0.1, sim_us_budget / 1e6)
            kw = dict(recv_kwargs or {})
            if msg_type is not None:
                kw['type'] = msg_type
            recv = getattr(self, '_orig_recv_match', None) or mav.recv_match
            deadline = time.time() + wall_timeout_s
            while True:
                remaining = deadline - time.time()
                if remaining <= 0:
                    return None
                m = recv(blocking=True, timeout=min(0.1, remaining), **kw)
                if m is None:
                    continue
                if condition is None or condition(m):
                    return m

        deadline_us = self.sim_time_us + sim_us_budget
        kw = dict(recv_kwargs or {})
        if msg_type is not None:
            kw['type'] = msg_type
        # Cheap check first — message might already be buffered.
        m = mav.recv_match(blocking=False, **kw)
        if m is not None and (condition is None or condition(m)):
            return m
        since_poll = 0
        while self.sim_time_us < deadline_us:
            t = self.step_one()
            if t is None:
                # SITL stopped acking — likely rebooting. Fall back to a
                # short wall-clock recv so the framework's reconnect path
                # can run; lockstep will resume once SITL is back.
                recv = getattr(self, '_orig_recv_match', None) or mav.recv_match
                return recv(blocking=True, timeout=0.5, **kw)
            since_poll += 1
            if since_poll < self.POLL_EVERY:
                continue
            since_poll = 0
            while True:
                m = mav.recv_match(blocking=False, **kw)
                if m is None:
                    break
                if condition is None or condition(m):
                    return m
        # Final drain in case message arrived on last tick.
        while True:
            m = mav.recv_match(blocking=False, **kw)
            if m is None:
                break
            if condition is None or condition(m):
                return m
        return None
