<p align="center"><a href="https://github.com/aris-radio"><img src="https://raw.githubusercontent.com/aris-radio/.github/main/brand/banner.svg" alt="ARIS Radio. One open language for every device." width="100%"></a></p>

# firmware-core

Everything in an ARISR module that does not depend on the microcontroller. `firmware-stm32f1xx` and
`firmware-stm32f4xx` add the vendor files and build the image. The port of the nRF52840 needs none, and that of the ESP32-S3 uses ESP-IDF.

| File | Purpose |
|---|---|
| `source/arisr_radio.c` | Finds out which radio chip is connected |
| `source/sx127x.c` | SX1276/77/78/79: LoRa (sync word `0xA5`, CAD, Semtech errata 2.1 and 2.3) and FSK at 50 kbit/s |
| `source/sx126x.c` | SX1262/SX1268: the same on the air. Finds a TCXO by itself; errata 15.1, 15.2 and 15.4 |
| `source/arisr_app.c` | Module application: radios, protocol, commands of the host, LEDs, recovery of a hung radio |
| `source/arisr_host.c` | Framing of the host interface, the same over USB serial and SPI |
| `source/arisr_store.c` | Configuration and frame counter in two flash pages; survives a power cut at any byte |
| `port/stm32/` | Board support and build rules shared by STM32F103 and STM32F411 |
| `port/nrf52/` | The RAK4631: nRF52840 with an SX1262. Start-up, memory map behind its bootloader, build rules and UF2 |
| `port/esp32s3/` | The Heltec WiFi LoRa 32 V3: ESP32-S3 with an SX1262, on ESP-IDF 5 |
| `emulation/` | Two boards with the **real binary** in [Renode](https://renode.io), joined by models of the SX1276 and SX1262. The ESP32-S3, in the QEMU of Espressif |

The protocol itself is in [`lib-protoarisr-c`](https://github.com/aris-radio/lib-protoarisr-c); clone it next to this repository.

## Tests

```bash
make test                                             # models of the SX1276 and SX1262, ASan + UBSan
emulation/run.sh f411 ../firmware-stm32f4xx/bin/*.elf # end to end, needs Renode and lib-arisr-c
emulation/run.sh f411 ../firmware-stm32f4xx/bin/*.elf sx1262    # an SX1276 on one board and an SX1262 on the other
emulation/run.sh nrf52840 firmware.elf                # two RAK4631
emulation/run.sh esp32s3 build-emulated               # two Heltec V3; needs qemu-system-xtensa instead of Renode
```

What they cover: provisioning, reliable delivery with a corrupted chunk, fragmentation, LoRa and FSK, both chips and one with the other, reboot without reusing a
counter, a hung radio, a host that stops reading, two radios, loss of power after every byte written to flash, and
300 000 steps of random host input.

Once in some hundreds of restarts an emulated board stops for ever in `b_link_send`, at the write to `USART1->CR1`: seen in Renode 1.16.1, where a store to a register never returns. If a run says
`FAIL configuration survives the restart`, look at the PC in the monitor of Renode before you suspect the firmware, and then repeat it.

`emulation/conformance_esp32s3.py` puts one of them in front of the [conformance examination](https://aris-radio.github.io/documentation/inside/conformance.html).

The QEMU of Espressif has no pins nor SPI for the radio. The firmware for it differs in one file, `wires_emulated.c`, which reaches the model through a serial
port; `wires_spi.c` is not tested there.

The emulator does not model the SPI slave mode, the power consumption or the real waves. [State of each part](https://aris-radio.github.io/documentation/status.html).

## Pins

Both STM32 boards use the same map. That of the RAK4631 is at the beginning of [its port](port/nrf52/port_nrf52840.c), and that of the Heltec V3 in [two](port/esp32s3/port_esp32s3.c) [files](port/esp32s3/wires_spi.c).

| Pin | Function | Pin | Function |
|---|---|---|---|
| PA4 / PA2 | NSS radio 1 / 2 | PB12 | HOST_NSS |
| PA3 / PA1 | RESET radio 1 / 2 | PB13 | HOST_SCK |
| PB0 / PB1 | DIO0 radio 1 / 2 (DIO1 of an SX1262) | PB14 | HOST_MISO |
| PA5 PA6 PA7 | SCK MISO MOSI, both radios | PB15 | HOST_MOSI |
| PA9 / PA10 | UART TX / RX, 115200 8N1 | PB10 | HOST_IRQ, high = the module has something to say |
| PC13 / PB8 / PB9 | LED status (active low) / TX / RX | PA0 | button to GND: broadcasts a test message |

An SX1262 goes in radio 1 and also needs BUSY on PB5, which on the boards with an SX1276 is an unused DIO1.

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
the change ([protocol, 4.2](https://aris-radio.github.io/documentation/inside/protocol.html#42-change-of-key)).

GPL-2.0-or-later.
