#!/usr/bin/env python3
# Copyright (C) 2025-2026 - ARIS Alliance
# SPDX-License-Identifier: GPL-2.0-or-later
"""Two ESP32-S3 in the QEMU of Espressif, and the two SX1262 that it does not have.
    esp32s3.py build-emulated [port]      the host interface of the boards is in port and port + 1

The firmware is the one of the board except for port/esp32s3/wires_emulated.c: the pins of the radio are orders of one byte to UART1.
The model is that of the SX1262 in Radios.cs, here in real time."""
import json
import os
import select
import signal
import socket
import subprocess
import sys
import tempfile
import time


class SX1262:
    def __init__(self):
        self.others, self.selected, self.faults = [], False, 0
        self.reset()

    def reset(self):
        self.reg, self.mod, self.pkt = bytearray(0x1000), bytearray(8), bytearray(9)
        self.reg[0x740], self.reg[0x741], self.reg[0x736], self.reg[0x6B8] = 0x14, 0x24, 0x0D, 0xA6
        self.buffer, self.c = bytearray(256), bytearray()
        self.fsk, self.irq, self.mask, self.mode, self.freq, self.length = True, 0, 0, 2, 0, 0
        self.todo = None                                        # (when, what): only one thing is under way
        self.hold = time.monotonic() + 0.0035

    # ---- the pins ----
    def busy(self): return time.monotonic() < self.hold
    def dio1(self): return bool(self.irq & self.mask)

    def select(self, on):
        if on:
            if self.busy():
                self.fault("access while BUSY")
            self.c = bytearray()
        elif self.selected and self.c:
            self.run()
        self.selected = on

    def fault(self, what):
        self.faults += 1
        print("SX1262:", what, file=sys.stderr, flush=True)

    def xfer(self, b):
        if not self.selected:
            return 0xFF
        self.c.append(b)
        op, i = self.c[0], len(self.c) - 2                      # i: byte after the opcode
        if i < 0:
            return 0x22
        if op == 0x12: return self.irq >> 8 if i == 1 else self.irq & 255
        if op == 0x13: return self.length if i == 1 else 0
        if op == 0x14: return 0 if i == 0 else 120 if self.fsk else 36 if i == 2 else 120       # -60 dBm, SNR 9 dB
        if op == 0x15: return 240
        if op == 0x1D and i >= 3: return self.reg[((self.c[1] << 8 | self.c[2]) + i - 3) & 0xFFF]
        if op == 0x1E and i >= 2: return self.buffer[(self.c[1] + i - 2) & 255]
        return 0

    # ---- the chip ----
    def run(self):
        op, c = self.c[0], self.c[1:]
        if op == 0x80: self.mode, self.todo = 2 + c[0], None
        elif op == 0x02: self.irq &= ~(c[0] << 8 | c[1])
        elif op == 0x08: self.mask = c[2] << 8 | c[3]
        elif op == 0x0D:
            for i, v in enumerate(c[2:]): self.reg[((c[0] << 8 | c[1]) + i) & 0xFFF] = v
        elif op == 0x0E:
            for i, v in enumerate(c[1:]): self.buffer[(c[0] + i) & 255] = v
        elif op == 0x86: self.freq = int.from_bytes(c[:4], "big")
        elif op == 0x89: self.hold = time.monotonic() + 0.0035
        elif op == 0x8A: self.fsk = c[0] == 0
        elif op == 0x8B: self.mod[:len(c)] = c
        elif op == 0x8C: self.pkt[:len(c)] = c
        elif op == 0x82: self.mode, self.todo = 5, None
        elif op == 0x83:
            size = self.pkt[6 if self.fsk else 3]
            frame = bytes(self.buffer[:size])
            self.mode, self.todo = 6, (time.monotonic() + self.airtime(size), lambda: self.sent(frame))
        elif op == 0xC5: self.mode, self.todo = 7, (time.monotonic() + 0.005, self.cad)

    def way(self):
        """What the other end must have equal"""
        return (self.freq >> 6, self.fsk, bytes(self.reg[0x6C0:0x6C4]) if self.fsk else (self.mod[0], self.reg[0x740] & 0xF0 | self.reg[0x741] >> 4))

    def airtime(self, size):
        if self.fsk:
            return (12 + size) * 160e-6
        sf, symbol = self.mod[0], (1 << self.mod[0]) / (125000 << (self.mod[1] - 4))
        n = max(-(-(8 * size - 4 * sf + 44) // (4 * (sf - 2 * self.mod[3]))) * (self.mod[2] + 4), 0) + 8
        return (12.25 + n) * symbol

    def sent(self, frame):
        self.mode, self.irq = 3, self.irq | 0x01
        for o in self.others:
            if o.mode == 5 and o.way() == self.way():
                o.buffer[:len(frame)], o.length = frame, len(frame)
                o.irq |= 0x0E if o.fsk else 0x16

    def cad(self):
        heard = any(o.mode == 6 and not o.fsk and o.freq >> 6 == self.freq >> 6 and o.mod[0] == self.mod[0] for o in self.others)
        self.mode, self.irq = 3, self.irq | (0x180 if heard else 0x80)

    def tick(self, now):
        if self.todo and now >= self.todo[0]:
            what, self.todo = self.todo[1], None
            what()


class Wires:
    """The orders of wires_emulated.c"""
    def __init__(self, radio, conn):
        self.radio, self.conn, self.data = radio, conn, False

    def feed(self, orders):
        r, out = self.radio, bytearray()
        for b in orders:
            if self.data:
                self.data = False
                out.append(r.xfer(b))
            elif b == 0x58: self.data = True                    # X
            elif b in b"Ss": r.select(b == 0x53)
            elif b in b"Rr":
                if b == 0x52: r.reset()
            elif b == 0x42: out.append(r.busy())                # B
            elif b == 0x44: out.append(r.dio1())                # D
        if out:
            self.conn.sendall(out)


def start(build, port, count):
    """Boards, their radios and the wires between them. The radios do not hear each other yet: see `others`"""
    parts = json.load(open(os.path.join(build, "flasher_args.json")))["flash_files"]
    folder = tempfile.mkdtemp()
    qemu = os.environ.get("QEMU", "qemu-system-xtensa")
    boards, radios, wires = [], [SX1262() for _ in range(count)], []
    for i in range(count):
        flash = bytearray(b"\xff" * (8 << 20))
        for at, name in parts.items():
            d = open(os.path.join(build, name), "rb").read()
            flash[int(at, 0):int(at, 0) + len(d)] = d
        efuse = bytearray(1024)
        efuse[0x18:0x1E] = bytes([i + 1, 0x33, 0x22, 0x11, 0x00, 0x02])     # RD_MAC_SPI_SYS_0 and 1: the MAC, from the last byte
        for name, d in (("flash", flash), ("efuse", efuse)):
            open("%s/%s%d" % (folder, name, i), "wb").write(d)
        s = socket.create_server(("127.0.0.1", 0))
        boards.append(subprocess.Popen([qemu, "-nographic", "-monitor", "none", "-machine", "esp32s3",
            "-drive", "file=%s/flash%d,if=mtd,format=raw" % (folder, i),
            "-drive", "file=%s/efuse%d,if=none,format=raw,id=efuse" % (folder, i), "-global", "driver=nvram.esp32s3.efuse,property=drive,value=efuse",
            "-serial", "tcp:127.0.0.1:%d,server=on,wait=off,nodelay=on" % (port + i), "-serial", "tcp:127.0.0.1:%d,nodelay=on" % s.getsockname()[1]],
            stdin=subprocess.DEVNULL))
        s.settimeout(20)
        conn = s.accept()[0]
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        wires.append(Wires(radios[i], conn))
    return boards, radios, wires


def main():
    boards, radios, wires = start(sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 3431, 2)
    radios[0].others, radios[1].others = [radios[1]], [radios[0]]
    signal.signal(signal.SIGTERM, lambda *_: sys.exit())
    try:
        while all(b.poll() is None for b in boards):
            now = time.monotonic()
            next_ = min([r.todo[0] - now for r in radios if r.todo] + [0.1])
            for conn in select.select([w.conn for w in wires], [], [], max(next_, 0))[0]:
                w = next(w for w in wires if w.conn is conn)
                w.feed(conn.recv(4096))
            for r in radios:
                r.tick(time.monotonic())
    finally:
        for b in boards:
            b.kill()


if __name__ == "__main__":
    main()
