#!/usr/bin/env python3
"""Compare two dataflash logs from lockstep runs for determinism.

Extracts the sim-time (TimeUS) sequence of RCIN and RCOU channel
transitions (and optionally MSG statustexts) from two onboard .BIN
logs. Two runs of the same test under SIM_LOCKSTEP=1 SIM_DETERMINISTIC=1
must produce IDENTICAL sequences - any divergence means an input is
still landing on a wall-clock-determined frame.

Usage:
  check_lockstep_determinism.py run1.BIN run2.BIN [--skip-msg]

Exit status: 0 identical, 1 diverged, 2 usage/parse error.
"""

import sys

from pymavlink import mavutil

RCIN_CHANNELS = ["C%u" % i for i in range(1, 15)]
RCOU_CHANNELS = ["C%u" % i for i in range(1, 15)]


def extract_transitions(path, include_msg=True):
    """Return a list of (TimeUS, kind, description) transitions."""
    mlog = mavutil.mavlink_connection(path)
    transitions = []
    last = {"RCIN": None, "RCOU": None}
    while True:
        m = mlog.recv_match(type=["RCIN", "RCOU", "MSG"])
        if m is None:
            break
        mtype = m.get_type()
        if mtype == "MSG":
            if include_msg:
                transitions.append((m.TimeUS, "MSG", m.Message))
            continue
        chans = RCIN_CHANNELS if mtype == "RCIN" else RCOU_CHANNELS
        vals = tuple(getattr(m, c, None) for c in chans)
        if last[mtype] is None:
            last[mtype] = vals
            transitions.append((m.TimeUS, mtype, "initial %s" % (vals,)))
            continue
        if vals != last[mtype]:
            changed = [
                "%s:%s->%s" % (chans[i], last[mtype][i], vals[i])
                for i in range(len(chans))
                if vals[i] != last[mtype][i]
            ]
            transitions.append((m.TimeUS, mtype, ",".join(changed)))
            last[mtype] = vals
    return transitions


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    include_msg = "--skip-msg" not in sys.argv
    values_only = "--values-only" in sys.argv
    if len(args) != 2:
        print(__doc__)
        return 2
    t1 = extract_transitions(args[0], include_msg=include_msg)
    t2 = extract_transitions(args[1], include_msg=include_msg)
    print("run1: %u transitions, run2: %u transitions" % (len(t1), len(t2)))
    if values_only:
        # Strip absolute TimeUS; compare only the (kind, description)
        # value sequence. Isolates real physics divergence from a pure
        # engage-point time-offset.
        v1 = [(k, d) for (_ts, k, d) in t1]
        v2 = [(k, d) for (_ts, k, d) in t2]
        n = min(len(v1), len(v2))
        for i in range(n):
            if v1[i] != v2[i]:
                print("VALUE DIVERGED at transition %u:" % i)
                for j in range(max(0, i - 3), min(n, i + 4)):
                    marker = ">>" if j == i else "  "
                    print("%s run1[%u]: %s" % (marker, j, v1[j]))
                    print("%s run2[%u]: %s" % (marker, j, v2[j]))
                return 1
        if len(v1) != len(v2):
            print("VALUE DIVERGED: prefix identical, lengths differ "
                  "(%u vs %u)" % (len(v1), len(v2)))
            return 1
        print("VALUE-IDENTICAL: all %u value-transitions match "
              "(time-offset ignored)" % len(v1))
        return 0
    n = min(len(t1), len(t2))
    for i in range(n):
        if t1[i] != t2[i]:
            print("DIVERGED at transition %u:" % i)
            for j in range(max(0, i - 3), min(n, i + 4)):
                marker = ">>" if j == i else "  "
                print("%s run1[%u]: %s" % (marker, j, (t1[j],)))
                print("%s run2[%u]: %s" % (marker, j, (t2[j],)))
            return 1
    if len(t1) != len(t2):
        print("DIVERGED: common prefix identical but lengths differ "
              "(%u vs %u); first extra:" % (len(t1), len(t2)))
        longer = t1 if len(t1) > len(t2) else t2
        print("  %s" % (longer[n],))
        return 1
    print("IDENTICAL: all %u transitions match" % len(t1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
