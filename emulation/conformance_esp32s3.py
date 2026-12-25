#!/usr/bin/env python3
# Copyright (C) 2025-2026 - ARIS Alliance
# SPDX-License-Identifier: GPL-2.0-or-later
"""Adapter between the examiner of the standard (documentation/conformance) and one emulated Heltec V3 with the real firmware.
    conformance.py -- python3 emulation/conformance_esp32s3.py build-emulated"""
import collections
import os
import select
import signal
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "../../lib-arisr-c/python")]
from arisr import Message, Module  # noqa: E402
from esp32s3 import start  # noqa: E402

PORT = 3441


class Examiner:
    """The other radio: it hears all that is on the channel of the device"""
    def __init__(self, radio):
        self.radio, self.mode, self.fsk, self.length, self.irq, self.freq, self.mod = radio, 5, False, 0, 0, 0, b"\0"
        self.waiting, self.free_at = collections.deque(), 0

    def way(self): return self.radio.way()

    @property
    def buffer(self): return self

    def __setitem__(self, _, frame): print("air", frame.hex(), flush=True)

    def tick(self, now):
        r = self.radio
        if self.waiting and r.mode == 5 and not r.irq and now >= self.free_at:      # it listens, and has read the one before
            frame = self.waiting.popleft()
            r.buffer[:len(frame)], r.length = frame, len(frame)
            r.irq |= 0x16
            self.free_at = now + 0.03


def main():
    boards, radios, wires = start(sys.argv[1], PORT, 1)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    air = Examiner(radios[0])
    radios[0].others = [air]

    def turn(seconds):
        now = time.monotonic()
        wait = min([seconds] + [r.todo[0] - now for r in radios if r.todo] + ([0.002] if air.waiting else []))
        if select.select([wires[0].conn], [], [], max(wait, 0))[0]:
            wires[0].feed(wires[0].conn.recv(4096))
        radios[0].tick(time.monotonic())
        air.tick(time.monotonic())

    class Io:                                                   # the serial port; while the driver waits, the radio goes on
        def __init__(self):
            import socket
            self.s = socket.create_connection(("127.0.0.1", PORT))
            self.s.setblocking(False)

        def write(self, b): self.s.sendall(b)

        def read(self, _):
            turn(0.002)
            try: return self.s.recv(4096)
            except BlockingIOError: return b""

    try:
        for _ in range(100): turn(0.02)
        m = Module(Io(), timeout=30)                            # each byte of the radio goes and comes back: slow in a busy computer
        m.configure(role="node", relay=True, region="IN865", mac="02:41:52:49:00:02", hello_s=60,
                    net_a=("a1150001", bytes(i * 0x11 for i in range(16))))
        print("can got send restart", flush=True)
        os.set_blocking(0, False)
        rest = b""
        while boards[0].poll() is None:
            for e in m.events(0):
                if isinstance(e, Message): print("got", e.origin, e.data.hex(), flush=True)
            m._pump()
            try: got = os.read(0, 65536)
            except BlockingIOError: continue
            if not got: return
            *lines, rest = (rest + got).split(b"\n")
            for w in (x.decode().split() for x in lines):
                if w[0] == "air": air.waiting.append(bytes.fromhex(w[1]))
                elif w[0] == "send": m.send(bytes.fromhex(w[2]), to=w[1], reliable=True)
                elif w[0] == "restart": m.request(0x03)         # AHI_SAVE: it restarts, and only the flash remains
    finally:
        for b in boards: b.kill()


if __name__ == "__main__":
    main()
