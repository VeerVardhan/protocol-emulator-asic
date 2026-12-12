<!---
Datasheet page for Tiny Tapeout. The full specification is in docs/isa.md and docs/registers.md.
-->

## How it works

PEMU is a programmable protocol emulator. Four identical engines, inspired by the RP2040 PIO, run small programs from a 64-word instruction memory split into two 32-word banks, each shared by a pair of engines. Each engine moves bits between 16-bit shift registers and an 8-pin window of the chip's 19 GPIOs at exact clock cycles, and exchanges 16-bit words with the host through 4-deep FIFOs.

The instruction set is a superset of PIO, so unmodified PIO programs such as `uart_tx`, `spi` and `i2c` from pico-examples assemble and run. On top of that, every engine has a link-layer toolkit: a programmable CRC (any polynomial up to 16 bits), a bit stuffer and destuffer, an NRZI line coder, an edge timestamp counter and a pattern matcher. These make link layers such as USB low-speed and CAN possible in software.

A prefetch stage keeps every instruction at exactly one cycle, including taken jumps. Each engine has a 16.8 fractional clock divider for exact baud rates.

The host (the RP2350 on the demo board) loads programs and moves data over an SPI link, oversampled by the chip clock.

## How to test

1. Drive SPI mode 0 on `ui[0]` (SCK), `ui[1]` (CS_n), `ui[2]` (MOSI); read MISO on `uo[0]`. Keep SCK at or below clk/8.
2. Read register 0x00: it returns 0x5045.
3. Assemble a program with `tools/pemu/asm.py`, write it to 0x80 + address, configure the engine registers at 0x40 + 16 n, set the GPIO owners, push data to the engine FIFO and enable the engine through CTRL (0x02).

The test in `test/test.py` does exactly this with the pico-examples UART transmitter on GPIO 8 (`uo[2]`).

## External hardware

None for UART, SPI and I2C (I2C needs pull-up resistors on the bidirectional pins). CAN needs a transceiver Pmod; USB low-speed needs series resistors and a pull-up.
