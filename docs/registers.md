# PEMU host interface and register map, version 1

## 1. Pins

| Pad | Use |
| --- | --- |
| `ui_in[0]` | host SPI SCK |
| `ui_in[1]` | host SPI CS_n |
| `ui_in[2]` | host SPI MOSI |
| `uo_out[0]` | host SPI MISO |
| `uo_out[1]` | host interrupt (active high) |
| `uio[0..7]` | GPIO 0..7, bidirectional, optional open-drain |
| `uo_out[2..7]` | GPIO 8..13, output only (inputs read back the output value) |
| `ui_in[3..7]` | GPIO 14..18, input only (writes are ignored) |

GPIO inputs pass through a 2-flop synchroniser unless their `SYNC_BYPASS` bit is set (then 1 flop). GPIOs 19 to 31 do not exist; they read as 0.

Each GPIO is driven by the engine named in its `OWNER` field, and only if the GPIO is inside that engine's window. Otherwise it outputs 0 and its direction is input. For an open-drain GPIO (`OD` bit set), the pad drives 0 when the engine drives 0 with direction output, and floats otherwise.

## 2. SPI protocol

SPI mode 0, MSB first, SCK at most `clk / 8` (6.25 MHz at 50 MHz). SCK and MOSI are oversampled by the chip clock, so there is only one clock domain.

A transaction starts with CS_n falling:

1. Command byte: bit 7 = 1 write / 0 read; bit 6 = 1 keep the address fixed (for FIFO bursts); bits 5:0 must be 0.
2. Address byte.
3. Data, 16 bits per register, MSB first. Writes take effect after each 16th bit. For reads, MISO carries the register value during the 16 bits that follow the address byte, and so on for each further word. Unless bit 6 is set, the address increments after each word.

Reading an engine's FIFO register samples the RX FIFO head when the word is captured (two clocks after the address byte, or after the previous word in a burst) and pops it only after all 16 bits of that word have been clocked out on MISO. A transfer aborted mid-word (CS_n raised early) therefore loses nothing. An empty RX FIFO reads as 0 and is not popped.

## 3. Register map

All registers are 16 bits. Unused bits read 0.

### 3.1 Global registers (0x00 to 0x0F)

| Addr | Name | Access | Fields |
| --- | --- | --- | --- |
| 0x00 | `ID` | R | 0x5045 ("PE") |
| 0x01 | `VERSION` | R | 0x0100 (ISA 1.0) |
| 0x02 | `CTRL` | RW | [3:0] `EN` per engine. Write-1 strobes (read 0): [7:4] `RESTART`, [11:8] `DIV_RESTART`, [15:12] `FLUSH` (empty both FIFOs) |
| 0x03 | `FSTAT` | R | [3:0] TX full, [7:4] TX empty, [11:8] RX full, [15:12] RX empty |
| 0x04 | `IRQ` | R / W | Read: [7:0] flags. Write: [7:0] write 1 to clear, [15:8] write 1 to set |
| 0x05 | `IRQ_EN` | RW | [7:0] flags that drive the interrupt pin |
| 0x06 | `OWNER0` | RW | 2 bits per GPIO, GPIO 0 to 7 |
| 0x07 | `OWNER1` | RW | GPIO 8 to 15 |
| 0x08 | `OWNER2` | RW | [5:0] GPIO 16 to 18 |
| 0x09 | `OD` | RW | [7:0] open-drain enable for GPIO 0 to 7 |
| 0x0A | `SYNC_BYPASS0` | RW | GPIO 0 to 15 |
| 0x0B | `SYNC_BYPASS1` | RW | [2:0] GPIO 16 to 18 |
| 0x0C | `GPIO_IN0` | R | synchronised inputs, GPIO 0 to 15 |
| 0x0D | `GPIO_IN1` | R | [2:0] GPIO 16 to 18 |

### 3.2 Engine registers (engine n at 0x40 + 16 n)

| Offset | Name | Access | Fields | Reset |
| --- | --- | --- | --- | --- |
| 0x0 | `FIFO` | W: push TX / R: pop RX | 16-bit word | – |
| 0x1 | `CLKDIV_INT` | RW | integer part, 0 = 65536 | 1 |
| 0x2 | `CLKDIV_FRAC` | RW | [7:0] fraction | 0 |
| 0x3 | `EXECCTRL` | RW | [4:0] `WRAP_BOTTOM`, [9:5] `WRAP_TOP`, [10] `SIDE_EN`, [11] `SIDE_PINDIR`, [14:12] `JMP_SEL`, [15] `STATUS_SEL` (0 TX level, 1 RX level) | WRAP_TOP = 31 |
| 0x4 | `SHIFTCTRL` | RW | [0] `AUTOPUSH`, [1] `AUTOPULL`, [2] `IN_SHIFTDIR` (1 = right), [3] `OUT_SHIFTDIR` (1 = right), [7:4] `PUSH_THRESH` (0 = 16), [11:8] `PULL_THRESH` (0 = 16), [14:12] `STATUS_N` | 0x000C |
| 0x5 | `PINCTRL` | RW | [2:0] `OUT_BASE`, [6:3] `OUT_COUNT` (0 to 8), [9:7] `SET_BASE`, [12:10] `SET_COUNT` (0 to 5), [15:13] `SIDESET_BASE` | 0 |
| 0x6 | `PINCTRL2` | RW | [2:0] `SIDESET_COUNT` (0 to 5), [5:3] `IN_BASE`, [8:6] `JMP_PIN`, [13:9] `WINBASE` | 0 |
| 0x7 | `PROGBASE` | RW | [5:0] address of local address 0; only [4:0] is used for fetching, inside the engine's bank (engines 0-1: words 0-31, engines 2-3: words 32-63), so writing the physical address 0-63 of the program works | 0 |
| 0x8 | `INSTR` | W: execute now / R: local PC | 16-bit instruction / [4:0] PC | – |
| 0x9 | `TOOLCFG` | RW | [3:0] `CRC_LEN - 1`, [4] `CRC_ALIGN`, [6:5] `LINE_MODE` (1 NRZI, 2 NRZI-1), [9:7] `STUFF_LIMIT` (0 = 8), [10] `STUFF_MODE` (0 polarity, 1 equal), [11] `STUFF_POL`, [14:12] `EDGE_PIN`, [15] `EDGE_PERIOD` | 0 |
| 0xA | `CRC_POLY` | RW | polynomial without the top bit | 0 |
| 0xB | `CRC_INIT` | RW | value loaded by `CRC_LOAD` and on restart | 0 |
| 0xC | `MATCH_VAL` | RW | | 0 |
| 0xD | `MATCH_MASK` | RW | | 0 |
| 0xE | `EDGECTRL` | RW | [1:0] `EDGE_MODE` | 0 |
| 0xF | `TSTAT` | R | [2:0] TX level, [6:4] RX level, [8] MATCH, [9] STUFF_SLOT, [10] STUFF_ERR, [11] EDGE, [12] CRC_ZERO, [15:13] TCTL levels | – |

`CRC` itself is read with `IN CRC` / `MOV ..., CRC` and written with `MOV CRC, ...` or `CRC_LOAD`; the host sees it through a forced `MOV ISR, CRC` + `PUSH` if needed.

### 3.3 Instruction memory (0x80 to 0xBF)

Physical words 0 to 63. Write while the engines that use them are disabled. Reads return the word.
