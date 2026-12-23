<p align="center"><a href="https://github.com/aris-radio"><img src="https://raw.githubusercontent.com/aris-radio/.github/main/brand/banner.svg" alt="ARIS Radio. One open language for every device." width="100%"></a></p>

# firmware-core

Everything in an ARISR module that does not depend on the microcontroller. `firmware-stm32f1xx` and
`firmware-stm32f4xx` add the vendor files and build the image.

| File | Purpose |
|---|---|
| `source/sx127x.c` | SX1276/77/78/79 driver: LoRa (sync word `0xA5`, CAD, Semtech errata 2.1 and 2.3) and FSK at 50 kbit/s |
| `source/arisr_app.c` | Module application: radios, protocol, commands of the host, LEDs, recovery of a hung radio |
| `source/arisr_host.c` | Framing of the host interface, the same over USB serial and SPI |
| `source/arisr_store.c` | Configuration and frame counter in two flash pages; survives a power cut at any byte |
| `port/stm32/` | Board support and build rules shared by STM32F103 and STM32F411 |
| `emulation/` | Two boards with the **real binary** in [Renode](https://renode.io), joined by an SX1276 model |

The protocol itself is in [`lib-protoarisr-c`](https://github.com/aris-radio/lib-protoarisr-c); clone it next to this repository.

## Tests

```bash
make test                                             # register-level SX1276 model, ASan + UBSan
emulation/run.sh f411 ../firmware-stm32f4xx/bin/*.elf # end to end, needs Renode and lib-arisr-c
```

What they cover: provisioning, reliable delivery with a corrupted chunk, fragmentation, LoRa and FSK, reboot without reusing a
counter, a hung radio, a host that stops reading, two radios, loss of power after every byte written to flash, and
300 000 steps of random host input.

What they do **not** cover: real radio, real timing of the SPI slave (Renode has no SPI slave mode), power consumption.
Nothing here has been run on physical hardware yet.

## Pins

Both boards use the same map.

| Pin | Function | Pin | Function |
|---|---|---|---|
| PA4 / PA2 | NSS radio 1 / 2 | PB12 | HOST_NSS |
| PA3 / PA1 | RESET radio 1 / 2 | PB13 | HOST_SCK |
| PB0 / PB1 | DIO0 radio 1 / 2 | PB14 | HOST_MISO |
| PA5 PA6 PA7 | SCK MISO MOSI, both radios | PB15 | HOST_MOSI |
| PA9 / PA10 | UART TX / RX, 115200 8N1 | PB10 | HOST_IRQ, high = the module has something to say |
| PC13 / PB8 / PB9 | LED status (active low) / TX / RX | PA0 | button to GND: broadcasts a test message |

Status LED: one blink every 2 s = running, 0.5 s = no network configured, 0.2 s = no radio found.

## Host interface

`0xA5 | length (2, type + payload) | type (1) | payload | CRC-16 CCITT (2, from length on)`, big endian.
Commands, reports and configuration items are listed in [`include/arisr_host.h`](include/arisr_host.h);
[`lib-arisr-c`](https://github.com/aris-radio/lib-arisr-c) implements them in C and Python.

* The module answers a command with `type | 0x80`, `0xF0` (done) or `0xF1` (refused, with the error code).
* **SPI** mode 0, up to 1 MHz, two independent byte streams. The module sends `0x00` as filler: while HOST_IRQ is high
  keep clocking. HOST_NSS may stay low for as long as wanted.
* If the host does not read, reports are discarded whole, never cut.
* Keys can be written but never read back.

`AHI_INFO` answer: board(1) state(1) protocol(1) role(1) mac(6) region(1) sf(1) frequency(4) bandwidth(4) radios(1, bit mask)
longest message(2) firmware version (text).

## Keys and counters

A key must never see the same frame counter twice. The module reserves counters in flash before using them, so power
cuts are safe. If the flash is wiped **and the same key is loaded again**, only the host can prevent the reuse: the
drivers send `CFG_COUNTER` = 4 × seconds since 2026-01-01, ahead of what a network can have used.

With `CFG_RADIO` = 1 the module leaves LoRa and uses FSK; `AHI_INFO` then says sf = 0. It is refused in US915 and AU915, whose rules
ask for 500 kHz or frequency hopping.

With `CFG_ADMIN` a module obeys orders by radio: `AHI_SET_KEY` gives it the next key of the network and `AHI_USE_KEY` starts
the change ([protocol, 4.2](https://github.com/aris-radio/documentation/blob/main/PROTOCOL.md#42-change-of-key)).

GPL-2.0-or-later.
