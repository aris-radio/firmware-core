#!/usr/bin/env python3
# Copyright (C) 2025-2026 - ARIS Alliance
# SPDX-License-Identifier: GPL-2.0-or-later
"""End to end: this script -> arisr (Python driver) -> UART -> real STM32F411 image -> SX1276 model -> air -> the other board."""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "../../lib-arisr-c/python"))
from arisr import ArisrError, Module, data, frame  # noqa: E402
from arisr.survey import summary, survey  # noqa: E402

KEY = bytes(range(16))


def connect(port):
    for _ in range(40):
        try:
            return Module("socket://127.0.0.1:%d" % port, timeout=4)
        except Exception:
            time.sleep(0.5)
    sys.exit("the emulation is not listening on %d" % port)


def until(what, check, seconds=60):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        try:
            r = check()
            if r:
                print("ok  ", what, flush=True)
                return r
        except ArisrError:
            pass
        time.sleep(0.3)
    sys.exit("FAIL " + what)


def explain(kind, error, trace):
    """Seen once and never again: an order without an answer. This says if it was the board or only the line."""
    sys.__excepthook__(kind, error, trace)
    for name, m in (("a", a), ("b", b)):
        try:
            print("afterwards", name, "answers:", m.info().state, m.stats(), flush=True)
        except Exception as e:
            print("afterwards", name, "does not:", e, "| half a frame:", vars(m.parser), flush=True)


PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 3401
a, b = connect(PORT), connect(PORT + 1)
sys.excepthook = explain
until("both boards answer", lambda: a.info() and b.info())
if a.info().state != "running":
    assert a.info().state == "unprovisioned"
    try:
        a.send("x")
        sys.exit("FAIL sending without a network was accepted")
    except ArisrError:
        print("ok   refuses to transmit before being provisioned")
for m in (a, b):
    m.configure(net_a=("ARIS", KEY), sf=7, region="KR920", hello_s=10)   # no duty cycle: the test does not have to wait
    until("configuration survives the restart", lambda: m.info().state == "running")
ia, ib = a.info(), b.info()
print("    ", ia)
assert ia.mac != ib.mac and ia.radios == 1 and ia.version.startswith("2.")
until("the boards discover each other", lambda: any(p.mac == ib.mac and p.reachable for p in a.peers()) and any(p.mac == ia.mac and p.reachable for p in b.peers()))

t = time.monotonic()
h = a.send("hello from A", to=ib.mac, reliable=True)
assert a.wait(h), "not delivered"
m = next(b.messages(10))
assert m.data == b"hello from A" and m.authenticated and m.origin == ia.mac
print("ok   reliable message, acknowledged")
size = ia.max_msg * 3 // 4
big = bytes(i * 7 & 255 for i in range(size))
assert b.wait(b.send(big, to=ia.mac, reliable=True), 60)
assert next(a.messages(10)).data == big
print("ok  ", size, "bytes, fragmented and reassembled")
t = summary(list(survey(a, ib.mac, count=5, interval=0)))
assert t["delivered"] == 5 and 5 <= t["transmissions"] <= 10 and t["rssi"] is not None and not t["relayed"], t
print("ok   link measured:", t)
try:
    a.send(bytes(ia.max_msg + 100))
    sys.exit("FAIL a message that does not fit was accepted")
except ArisrError as e:
    print("ok   refuses what does not fit:", e)
a.io.write(b"\xa5\x00\x09garbage" + frame(1)[:-1] + b"\x00")
until("resynchronises after garbage", lambda: a.info().mac == ia.mac)      # the emulated UART has no baud rate: bytes may be lost
# After a restart the destination has forgotten what it received, but not up to where. The attack itself: lib-protoarisr-c/test
list(b.events(1))
assert a.wait(a.send("before", to=ib.mac, reliable=True))
b.request(0x03)                     # save without changes: it only restarts
until("restarts", lambda: b.info().state == "running")
time.sleep(2)
list(b.events(1))
assert a.wait(a.send("after the restart", to=ib.mac, reliable=True))
assert [m.data for m in b.messages(3)] == [b"after the restart"]
print("ok   accepts new messages at once after a restart")

# The network moves to another key by radio
admin, key = bytes(range(100, 116)), bytes(range(50, 66))
assert not a.set_key(key, ib.mac, admin, timeout=10), "obeyed without an administration key"
b.configure(admin_key=admin)
until("restarts with an administration key", lambda: b.info().state == "running")
assert a.wait(a.send("again", to=ib.mac, reliable=True))
assert a.set_key(key, ib.mac, admin) and a.set_key(key)
a.use_key()
time.sleep(5)
list(b.events(1))
for restart in (False, True):
    if restart:
        b.request(0x03)
        time.sleep(1)
        until("restarts with the new key", lambda: b.info().state == "running")
    assert a.wait(a.send("new key", to=ib.mac, reliable=True))
    assert [m.data for m in b.messages(3)] == [b"new key"]
print("ok   the network changes its key by radio")

# The same boards without LoRa: FSK at 50 kbit/s, and a message that any maker understands
for m in (a, b):
    m.configure(radio="fsk50")
    until("restarts with FSK", lambda: m.info().state == "running" and m.info().sf == 0)
until("they find each other with FSK", lambda: all(any(p.mac == o and p.reachable for p in m.peers()) for m, o in ((a, ib.mac), (b, ia.mac))))
assert a.wait(a.send(big, to=ib.mac, reliable=True), 60) and next(b.messages(10)).data == big
body = data.pack(temperature=21.5, battery=80, switch=[1, 0])
assert b.wait(b.send(body, to=ia.mac, reliable=True, type=data.MEASURES))
m = next(x for x in a.messages(10) if x.type == data.MEASURES)
assert m.data == body and m.authenticated
print("ok   FSK:", size, "bytes one way, and back:", data.text(m.data))
print("    ", a.stats())

# Orders from afar: LoRa again, in the channel of 500 mW. This board has one radio: what is kept for a second one does not disturb
for m in (a, b):
    m.configure(radio="lora", region="EU869", sf=9, power=20, radio_b="fsk50", region_b="EU868")
    until("restarts in 869.525 MHz", lambda: m.info().state == "running" and m.info().freq_hz == 869525000 and m.info().sf == 9)
assert a.second_radio() == {"radio_b": "fsk50", "region_b": "EU868"}
until("they find each other in EU869", lambda: any(p.mac == ib.mac and p.reachable for p in a.peers()))
list(b.events(0))
a.send(data.pack(switch=[1]), type=data.COMMANDS)
m = next(x for x in b.messages(20) if x.type == data.COMMANDS)
assert m.authenticated and data.text(m.data) == data.text(data.pack(switch=[1]))
print("ok   order to everybody in EU869:", data.text(m.data))
print("emulation test passed")
