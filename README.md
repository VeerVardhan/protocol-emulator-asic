![](../../workflows/gds/badge.svg) ![](../../workflows/docs/badge.svg) ![](../../workflows/test/badge.svg)

# PEMU: a programmable protocol emulator ASIC

PEMU is a chip for the [Jane Street Protocol Emulator ASIC competition](https://blog.janestreet.com/protocol-emulator-asic-competition/),
built for IHP 130 nm through Tiny Tapeout (8x4 tiles). A host (e.g. an RP2350)
loads small programs over SPI, and four programmable engines then speak
serial protocols on 19 GPIOs, including protocols nobody had in mind when
the chip was designed.

## What is inside

| Block | Summary |
| --- | --- |
| 4 engines | PIO-compatible instruction set (pioasm programs assemble unchanged), 16-bit data path, 4-deep TX/RX FIFOs, 16.8 fractional clock divider, 8-pin window anywhere on the 19 GPIOs |
| Prefetch stage | Instruction register with same-cycle next-PC fetch: jumps cost nothing, one instruction per tick |
| Link-layer toolkit (per engine) | Serial CRC (1-16 bits, any polynomial), bit stuffing / destuffing (CAN and USB styles), NRZI line coding, edge timestamp unit, MATCH flag |
| Instruction memory | 64 x 16-bit words in two 32-word banks (engines 0-1 and 2-3), position-independent programs |
| Host link | SPI target (mode 0), register map in [docs/registers.md](docs/registers.md) |

The instruction set is specified in [docs/isa.md](docs/isa.md).

## Repository map

| Path | Contents |
| --- | --- |
| `src/` | RTL: `project.v` (Tiny Tapeout top), `pemu_host_spi.v`, `pemu_core.v`, `pemu_engine.v` |
| `tools/pemu/` | Python golden model (cycle-accurate), assembler, host helpers, protocol peers, reference encoders |
| `programs/` | Example programs: UART TX/RX, SPI, I2C, CAN, USB low speed, pulse capture, UART address filter |
| `tools/tests/` | Programs on the model against independent peer models and reference encoders |
| `test/` | cocotb: full chip over the real SPI link (`test.py`), random lockstep RTL vs model and demo replay (`test/core/`) |
| `feasibility/` | Early area and timing study that fixed the architecture |

## Verification in one paragraph

Three independent descriptions of behaviour are compared against each
other. (1) The **golden model** is checked against **protocol peers and textbook
encoders** that share no code with it (UART, SPI, I2C, CAN CRC-15 and
stuffing, USB NRZI, stuffing and CRC16). (2) The **RTL** is checked against the
**model on every clock**: random programs and host traffic, plus exact replays
of the demos, comparing the full state of all engines. Injected bugs in
either side are caught within a few hundred clocks. (3) The full chip runs
the protocol programs end to end through the real SPI host interface.

## Running the tests

```
pip install -r test/requirements.txt pytest
python -m pytest -q tools/tests                 # model + programs (seconds)
cd test && make                                 # full chip over SPI (cocotb + iverilog)
cd test/core && make SEED=3 CYCLES=20000        # random lockstep
cd test/core && make COCOTB_TEST_MODULES=test_demos   # CAN/USB demos on RTL
```

## Assembling a program

```
python -c "import sys; sys.path.insert(0,'tools'); from pemu.asm import assemble_file; \
print([hex(w) for w in assemble_file('programs/uart_tx.pasm').words])"
```

## License

Apache-2.0 (see LICENSE). Programs derived from pico-examples keep their
BSD-3-Clause notice.
