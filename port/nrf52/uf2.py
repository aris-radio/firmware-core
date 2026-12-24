#!/usr/bin/env python3
# Copyright (C) 2025-2026 - ARIS Alliance
# SPDX-License-Identifier: GPL-2.0-or-later
"""uf2.py image.bin address image.uf2: the format that is loaded by copying a file to the disk that the board shows."""
import struct
import sys

FAMILY = 0xADA52840                 # nRF52840


def uf2(image, address):
    blocks = [image[i:i + 256].ljust(256, b"\xff") for i in range(0, len(image), 256)]
    return b"".join(struct.pack("<8I476sI", 0x0A324655, 0x9E5D5157, 0x2000, address + i * 256, 256, i, len(blocks), FAMILY, b, 0x0AB16F30)
                    for i, b in enumerate(blocks))


if __name__ == "__main__":
    with open(sys.argv[1], "rb") as i, open(sys.argv[3], "wb") as o:
        o.write(uf2(i.read(), int(sys.argv[2], 0)))
