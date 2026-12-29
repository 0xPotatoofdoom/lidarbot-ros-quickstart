#!/usr/bin/env python3
"""Half-duplex IR for the camera head: send on /dev/ir-tx, receive on /dev/ir-rx, and drop what
the receiver picks up while we send.

The transmitter and receiver sit side by side facing forward, so anything in front of the rover
bounces our own transmissions back. With the divider between them the echo no longer decodes,
but it still fills the receive line with fragments while we send (2026-12-20: about 2,200 edges
for 20 Sharp frames with a person in front), which would corrupt a real signal arriving at the
same time. Every send records its time window in STATE_FILE; the receiver drops any frame that
overlaps a send or the GUARD_S after it. One shared file, so separate processes blank each other.

    python3 ir_link.py send sharp:0x116 [-n 3]     # any ir-ctl scancode: nec:0x.., rc5:0x.., ...
    python3 ir_link.py listen [--show-echo]          # print frames as they arrive
    python3 ir_link.py selftest [-n 10]              # send while listening: every echo dropped?

In code:
    from ir_link import send, Receiver
    send("sharp:0x116")
    for frame in Receiver():        # Frame(start, end, samples), echoes already dropped
        ...
"""
from __future__ import annotations

import argparse
import fcntl
import os
import struct
import subprocess
import sys
import threading
import time
from collections import Counter
from dataclasses import dataclass

TX_DEV = os.environ.get("IR_TX_DEV", "/dev/ir-tx")
RX_DEV = os.environ.get("IR_RX_DEV", "/dev/ir-rx")
STATE_FILE = os.environ.get("IR_STATE_FILE", "/dev/shm/rover-ir-tx")
GUARD_S = 0.10            # after a send ends, still treat arrivals as our echo this long
SENDING_S = 5.0           # provisional window while a send runs (replaced when it finishes)
FRAME_GAP_US = 10_000     # a longer space (or a driver timeout) ends a frame

# LIRC mode2 samples: 32 bits, type in the top byte, duration (us) in the low 24.
SPACE, PULSE, FREQUENCY, TIMEOUT, OVERFLOW = 0, 1, 2, 3, 4


@dataclass(frozen=True)
class Frame:
    start: float                       # time.monotonic() of the first sample
    end: float                         # of the last
    samples: tuple[tuple[str, int], ...]   # ("pulse" | "space", microseconds)

    def mode2(self) -> str:
        """As `ir-ctl -r --mode2` prints it, for ir_decode."""
        return "".join(f"{kind} {us}\n" for kind, us in self.samples) + "timeout 0\n"


# --- the send window, shared between processes -------------------------------------------------

def _write_window(start: float, end: float) -> None:
    old = os.umask(0)
    try:
        fd = os.open(STATE_FILE, os.O_RDWR | os.O_CREAT, 0o666)
    finally:
        os.umask(old)
    with os.fdopen(fd, "r+") as f:
        f.seek(0)
        f.write(f"{start:.6f} {end:.6f}\n")
        f.truncate()


def read_window() -> tuple[float, float] | None:
    try:
        with open(STATE_FILE) as f:
            start, end = (float(x) for x in f.read().split()[:2])
        return start, end
    except (OSError, ValueError):
        return None


def is_echo(start: float, end: float, window: tuple[float, float] | None, guard: float = GUARD_S) -> bool:
    """Does a frame received over [start, end] overlap the send window or its guard time?"""
    if window is None:
        return False
    tx_start, tx_end = window
    return start <= tx_end + guard and end >= tx_start


def send(scancode: str, repeat: int = 1, gap_s: float = 0.1) -> None:
    """Send an ir-ctl scancode ("sharp:0x116", "nec:0x40bf", ...) `repeat` times. Senders queue
    on a lock, and the receiver ignores everything from the start of the send to GUARD_S after."""
    lock = open(STATE_FILE + ".lock", "a")
    try:
        fcntl.flock(lock, fcntl.LOCK_EX)
        start = time.monotonic()
        _write_window(start, start + SENDING_S)            # blank now, even if the send hangs
        try:
            for i in range(repeat):
                if i:
                    time.sleep(gap_s)
                subprocess.run(["ir-ctl", "-d", TX_DEV, "-S", scancode], check=True,
                               capture_output=True, timeout=SENDING_S)
        finally:
            _write_window(start, time.monotonic())
    finally:
        lock.close()


# --- receiving ---------------------------------------------------------------------------------

def split_frames(samples: list[tuple[float, int, int]]) -> tuple[list[Frame], list[tuple[float, int, int]]]:
    """Group (time read, type, microseconds) samples into frames; return the frames and the
    samples of a frame still in progress."""
    frames: list[Frame] = []
    cur: list[tuple[float, int, int]] = []
    for s in samples:
        t, kind, us = s
        if kind == TIMEOUT or kind == OVERFLOW or (kind == SPACE and us > FRAME_GAP_US):
            if any(k == PULSE for _, k, _ in cur):
                frames.append(Frame(cur[0][0], cur[-1][0],
                                    tuple(("pulse" if k == PULSE else "space", u) for _, k, u in cur)))
            cur = []
        elif kind in (PULSE, SPACE):
            if cur or kind == PULSE:                       # a frame starts with a pulse
                cur.append(s)
    return frames, cur


class Receiver:
    """Frames from the receiver as they arrive, without our own echoes (keep_echo to see them)."""

    def __init__(self, dev: str = RX_DEV, keep_echo: bool = False):
        self.fd = os.open(dev, os.O_RDONLY)
        self.keep_echo = keep_echo
        self.dropped = 0
        self.last_echo: Frame | None = None

    def close(self) -> None:
        os.close(self.fd)

    def __iter__(self):
        pending: list[tuple[float, int, int]] = []
        while True:
            data = os.read(self.fd, 4 * 256)
            now = time.monotonic()
            for (v,) in struct.iter_unpack("<I", data[: len(data) // 4 * 4]):
                pending.append((now, v >> 24, v & 0xFFFFFF))
            frames, pending = split_frames(pending)
            window = read_window() if frames else None
            for f in frames:
                if is_echo(f.start, f.end, window):
                    self.dropped += 1
                    self.last_echo = f
                    if not self.keep_echo:
                        continue
                yield f


def describe(frame: Frame) -> str:
    """Sharp frames as address/command, anything else by size."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import ir_decode
    found = ir_decode.frames(frame.mode2())
    if found:
        addr, cmd, exp, _ = ir_decode.sharp(found[0])
        return f"sharp address {addr} command 0x{cmd:02x}" + ("" if exp else " (inverted copy)")
    pulses = sum(1 for k, _ in frame.samples if k == "pulse")
    return f"{pulses}-pulse frame, {sum(u for _, u in frame.samples) / 1000:.1f} ms (not Sharp)"


# --- command line ------------------------------------------------------------------------------

def cmd_send(args) -> int:
    send(args.scancode, args.n, args.gap)
    print(f"sent {args.scancode} x{args.n}")
    return 0


def cmd_listen(args) -> int:
    rx = Receiver(keep_echo=args.show_echo)
    print(f"listening on {RX_DEV} (Ctrl-C to stop)", flush=True)
    try:
        for f in rx:
            echo = " [echo]" if args.show_echo and is_echo(f.start, f.end, read_window()) else ""
            print(f"{time.strftime('%H:%M:%S')} {describe(f)}{echo}", flush=True)
    except KeyboardInterrupt:
        pass
    print(f"{rx.dropped} echo frames dropped")
    return 0


def cmd_selftest(args) -> int:
    """Send while listening: frames that get through the blanking are leaks."""
    rx = Receiver(keep_echo=True)
    passed: list[Frame] = []
    echoes: list[Frame] = []
    stop = threading.Event()

    def listen():
        for f in rx:
            (echoes if is_echo(f.start, f.end, read_window()) else passed).append(f)
            if stop.is_set():
                return

    threading.Thread(target=listen, daemon=True).start()
    time.sleep(0.5)
    for _ in range(args.n):
        send(args.scancode)
        time.sleep(1.0)
    stop.set()
    time.sleep(0.3)
    print(f"sent {args.n} x {args.scancode}: {len(echoes)} echo frames dropped, {len(passed)} let through")
    for desc, n in Counter(describe(f) for f in passed).most_common():
        print(f"  let through: {desc} x{n}")
    return 0 if not passed else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("send", help="send a scancode")
    s.add_argument("scancode", help="ir-ctl scancode, e.g. sharp:0x116")
    s.add_argument("-n", type=int, default=1, help="times to send")
    s.add_argument("--gap", type=float, default=0.1, help="seconds between repeats")
    s.set_defaults(fn=cmd_send)
    l = sub.add_parser("listen", help="print received frames")
    l.add_argument("--show-echo", action="store_true", help="also print our own echoes, marked")
    l.set_defaults(fn=cmd_listen)
    t = sub.add_parser("selftest", help="send while listening; nothing should get through")
    t.add_argument("-n", type=int, default=10)
    t.add_argument("--scancode", default="sharp:0x116")
    t.set_defaults(fn=cmd_selftest)
    args = ap.parse_args()
    return args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
