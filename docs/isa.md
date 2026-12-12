# PEMU instruction set, version 1

PEMU is a programmable protocol emulator. It has four identical **engines**. Each engine runs a small program from a 64-word instruction memory in two 32-word banks (each shared by two engines), moves bits between shift registers and pins at exact clock cycles, and exchanges 16-bit words with the host through FIFOs.

The instruction set is a superset of the RP2040 PIO instruction set, with three differences:

* The data path is 16 bits wide: X, Y, ISR, OSR and FIFO words are 16 bits.
* Each engine sees an 8-pin **window** of the chip's GPIOs.
* Each engine has a **link-layer toolkit**: a CRC unit, a bit stuffer/destuffer, an NRZI line coder, an edge timestamp unit and a pattern matcher. Programs reach the toolkit through encodings that are reserved in PIO, so ordinary PIO programs still assemble and run.

This document is the contract between the RTL (`src/`), the golden model (`tools/pemu/model.py`) and the assembler (`tools/pemu/asm.py`). When they disagree, this document decides, and the other two are fixed.

## 1. Terms

| Term | Meaning |
| --- | --- |
| clock | One cycle of the chip clock `clk` (target 50 to 60 MHz). |
| tick | A clock in which the engine's clock divider fires. Instructions execute on ticks. With divider 1.0, every clock is a tick. |
| window | The 8 GPIOs an engine can see, `GPIO[(WINBASE + i) mod 32]` for `i = 0..7`. GPIOs 19 to 31 do not exist: they read as 0 and writes to them are ignored. |
| local address | A 5-bit instruction address inside an engine's program, 0 to 31. |
| physical address | `32 * bank + ((PROGBASE + local) mod 32)`, the word actually read from instruction memory, where `bank` = engine number / 2: engines 0 and 1 run from words 0-31, engines 2 and 3 from words 32-63. Programs are position independent within a bank. |

## 2. Engine state

| State | Width | Reset / restart value |
| --- | --- | --- |
| PC (local) | 5 | 0 |
| X, Y | 16 each | 0 |
| ISR, OSR | 16 each | 0 |
| ISR count | 0..16 | 0 |
| OSR count | 0..16 | 16 (OSR starts empty) |
| delay counter | 5 | 0 |
| instruction register (prefetched `imem[PC]`, or the EXEC'd instruction while EXEC is pending) + EXEC pending | 16 + 1 | `imem[PROGBASE]`, 0 |
| IRQ-wait flag | 1 | 0 |
| refetch flag | 1 | 0 |
| pin outputs, pin directions (window-relative) | 8 + 8 | 0 (kept on restart) |
| TX FIFO, RX FIFO | 4 x 16 each | empty (kept on restart; cleared by FLUSH) |
| clock divider counter + fraction accumulator | 16 + 8 | 0 |
| toolkit: CRC, run counter, last bit, stuff error, line state, enables | see section 6 | see section 6 |
| edge unit: free-running counter, STAMP, edge flag, previous pin | 16 + 16 + 1 + 1 | 0 |

## 3. Instruction format

Every instruction is 16 bits:

```
 15  13 12        8 7     5 4       0
+------+-----------+-------+---------+
|opcode| delay/side|  f1   |   f2    |
+------+-----------+-------+---------+
```

* **Delay/side-set field (bits 12:8).** The top `SIDESET_COUNT` bits are side-set; the rest are a delay of 0 to 31 ticks. If `SIDE_EN` is 1, the top side-set bit is an enable and the next `SIDESET_COUNT - 1` bits are pin values; otherwise all `SIDESET_COUNT` bits are pin values. `SIDESET_COUNT` is 0 to 5.
* **Side-set** writes pins (or pin directions if `SIDE_PINDIR`) starting at `SIDESET_BASE` in the window, on every tick the instruction is evaluated, including ticks on which it stalls. If side-set and the instruction write the same pin on the same tick, side-set wins.
* **Delay** is applied after the instruction completes. A stalled instruction does not start its delay until it completes. Delay is ignored on `OUT EXEC` and `MOV EXEC`.

## 4. Instructions

`n` is a bit count from f2: 1 to 16, where 0 means 16 and 17 to 31 also mean 16.

### 4.1 JMP (000)

`f1` = condition, `f2` = local target address.

| f1 | Condition | Note |
| --- | --- | --- |
| 0 | always | |
| 1 | `!X` | X == 0 |
| 2 | `X--` | jump if X != 0; X is decremented either way |
| 3 | `!Y` | Y == 0 |
| 4 | `Y--` | as X-- |
| 5 | `X!=Y` | |
| 6 | `PIN` | the condition selected by `JMP_SEL` (section 6.6). With `JMP_SEL` = 0 this is window pin `JMP_PIN`, as in PIO. |
| 7 | `!OSRE` | OSR count < pull threshold |

Taken jumps cost no extra tick. This is guaranteed by the prefetch stage (section 8).

### 4.2 WAIT (001)

`f1[2]` = polarity, `f1[1:0]` = source, `f2` = index. The engine stalls until the selected bit equals the polarity.

| Source | Bit tested |
| --- | --- |
| 0 `GPIO` | `GPIO[f2]`, absolute index 0..31 |
| 1 `PIN` | window pin `(IN_BASE + f2) mod 8` |
| 2 `IRQ` | IRQ flag (section 7). `WAIT 1 IRQ` clears the flag when the wait completes. |
| 3 `FLAG` **(new)** | toolkit flag `f2[2:0]` (section 6.6) |

### 4.3 IN (010)

`f1` = source, shifts `n` bits of the source into the ISR.

| f1 | Source |
| --- | --- |
| 0 | `PINS`: the window rotated right by `IN_BASE`, zero-extended to 16 bits |
| 1 | X |
| 2 | Y |
| 3 | NULL (zeros) |
| 4 | `CRC` **(new)**: the CRC register, aligned per `CRC_ALIGN` |
| 5 | `STAMP` **(new)**: the edge timestamp; reading it clears the edge flag |
| 6 | ISR |
| 7 | OSR |

The low `n` bits of the source are used. Shift left: `ISR = (ISR << n) | src`. Shift right: `ISR = (ISR >> n) | (src << (16 - n))`. ISR count becomes `min(16, count + n)`.

Autopush: if `AUTOPUSH` is set and the new count reaches `PUSH_THRESH`, the new ISR value is pushed to the RX FIFO and ISR and its count are cleared. If the RX FIFO is full, the instruction stalls and nothing changes.

`IN PINS, 1` with any toolkit enable set is a **stream IN** (section 6.3).

### 4.4 OUT (011)

`f1` = destination, shifts `n` bits out of the OSR.

| f1 | Destination |
| --- | --- |
| 0 | `PINS`: `OUT_COUNT` pins from `OUT_BASE` |
| 1 | X |
| 2 | Y |
| 3 | NULL |
| 4 | `PINDIRS` |
| 5 | `PC`: costs one extra clock (section 8) |
| 6 | ISR (ISR count becomes n) |
| 7 | `EXEC`: the data is executed as the next instruction |

Shift left: data = top `n` bits of OSR, `OSR <<= n`. Shift right: data = low `n` bits, `OSR >>= n`. OSR count becomes `min(16, count + n)`.

Autopull: if `AUTOPULL` is set and OSR count >= `PULL_THRESH` when the OUT starts, the OSR is first refilled from the TX FIFO (count 0). If the TX FIFO is empty, the instruction stalls.

`OUT PINS, 1` with any toolkit enable set is a **stream OUT** (section 6.2).

### 4.5 PUSH / PULL (100)

`f1[2]` = 0 PUSH / 1 PULL, `f1[1]` = IfFull / IfEmpty, `f1[0]` = Block. `f2` must be 0.

* PUSH: if IfFull and ISR count < `PUSH_THRESH`, do nothing. Otherwise push ISR to the RX FIFO and clear ISR and its count. If the FIFO is full: stall if Block, else do nothing (the ISR is still cleared).
* PULL: if IfEmpty and OSR count < `PULL_THRESH`, do nothing. Otherwise load OSR from the TX FIFO (count 0). If the FIFO is empty: stall if Block, else copy X into OSR (count 0).

### 4.6 MOV (101)

`f1` = destination, `f2[4:3]` = operation, `f2[2:0]` = source.

| Code | Destination | Source |
| --- | --- | --- |
| 0 | PINS (`OUT_COUNT` pins from `OUT_BASE`) | PINS |
| 1 | X | X |
| 2 | Y | Y |
| 3 | `CRC` **(new)**: sets the CRC register (low `CRC_LEN` bits) | NULL |
| 4 | EXEC | `CRC` **(new)**, aligned per `CRC_ALIGN` |
| 5 | PC (costs one extra clock) | STATUS: all ones if the selected FIFO level < `STATUS_N`, else 0 |
| 6 | ISR (count 0) | ISR |
| 7 | OSR (count 0) | OSR |

Operation: 0 none, 1 invert (`~`), 2 bit-reverse (`::`, 16 bits), 3 reserved (none).

### 4.7 IRQ (110)

`f1[1]` = Clear, `f1[0]` = Wait, `f2` = index (bit 4 = relative). Set raises the flag; Set+Wait raises it, then stalls until another agent clears it; Clear lowers it. A relative index adds the engine number to bits 1:0, modulo 4.

### 4.8 SET (111)

`f1` = destination, `f2` = 5-bit immediate.

| f1 | Destination |
| --- | --- |
| 0 | PINS (`SET_COUNT` pins from `SET_BASE`) |
| 1 | X (zero-extended) |
| 2 | Y |
| 4 | PINDIRS |
| 5 | `TCTL` **(new)**: toolkit control (section 6.1) |
| 3, 6, 7 | reserved (no effect) |

## 5. Clock divider

Each engine has `CLKDIV_INT` (16 bits, 0 means 65536) and `CLKDIV_FRAC` (8 bits). On each clock while the engine is enabled, the divider computes the current period `P = INT + carry`, where `carry` is 1 if `acc + FRAC >= 256`. If `cnt >= P - 1`, the clock is a tick: `cnt = 0` and `acc = (acc + FRAC) mod 256`. Otherwise `cnt = cnt + 1`. With INT = 1 and FRAC = 0 every clock is a tick.

## 6. Link-layer toolkit (new)

### 6.1 TCTL (written by `SET TCTL, imm5`)

| Bit | Name | Kind |
| --- | --- | --- |
| 0 | `CRC_EN` | level: stream bits are fed into the CRC |
| 1 | `STUFF_EN` | level: stream bits are stuffed / destuffed |
| 2 | `LINE_EN` | level: stream bits are line-coded (NRZI) |
| 3 | `CRC_LOAD` | strobe: CRC = `CRC_INIT` |
| 4 | `LINK_RESET` | strobe: run counter = 0, last bit = 1, stuff error = 0, line state = 1 |

Each `SET TCTL` overwrites all three level bits.

### 6.2 Stream OUT (`OUT PINS, 1` with any enable set)

1. **Stuff slot.** If `STUFF_EN` and run counter == `STUFF_LIMIT`, this OUT sends a stuff bit `s` and does not touch the OSR (no shift, no count change, no autopull, no stall). `s` = NOT last bit in equal mode, NOT `STUFF_POL` in polarity mode. The CRC is not fed.
2. **Data bit.** Otherwise the OUT behaves as a normal `OUT PINS, 1` (including autopull and stall). The data bit `d` updates the run counter (equal mode: `run = (d == last) ? run + 1 : 1`; polarity mode: `run = (d == STUFF_POL) ? run + 1 : 0`) when `STUFF_EN`, and is fed to the CRC when `CRC_EN`.
3. After a stuff bit, the run counter becomes 1 in equal mode and 0 in polarity mode. The last bit becomes the bit sent.
4. **Line coding.** With `LINE_EN`, the pin gets the line level `L`: NRZI mode keeps the level for a 1 and toggles it for a 0 (USB); NRZI-1 mode toggles for a 1. The line state becomes `L`. Without `LINE_EN` the pin gets the bit itself.

Only the pin at `OUT_BASE` is written.

### 6.3 Stream IN (`IN PINS, 1` with any enable set)

1. The raw bit `r` is window pin `IN_BASE`. With `LINE_EN` it is decoded: NRZI gives `b = (r == line state)`, NRZI-1 gives `b = (r != line state)`; then line state = `r`. Without `LINE_EN`, `b = r`.
2. **Stuff slot.** If `STUFF_EN` and run counter == `STUFF_LIMIT`, `b` is a stuff bit: it is dropped (ISR unchanged, no autopush, no stall). If `b` differs from the expected stuff value, the sticky stuff error flag is set. The run counter and last bit update as for a stuffed OUT.
3. **Data bit.** Otherwise `b` is shifted in as a normal `IN` of one bit (including autopush and stall), updates the run counter, and is fed to the CRC when `CRC_EN`.

If the instruction stalls, no toolkit state changes.

### 6.4 CRC unit

A serial CRC of length `CRC_LEN` (1 to 16 bits) with polynomial `CRC_POLY` in normal (MSB-first) form, without the implicit top bit. Each fed bit `d` does:

```
fb  = CRC[LEN-1] XOR d
CRC = ((CRC << 1) XOR (fb ? POLY : 0)) AND mask(LEN)
```

Bits are fed in wire order, so the same unit serves MSB-first and LSB-first protocols. `IN CRC` and `MOV src CRC` return the CRC right-aligned (`CRC_ALIGN` = 0) or left-aligned so that bit `LEN-1` lands in bit 15 (`CRC_ALIGN` = 1).

### 6.5 Edge timestamp unit

A 16-bit counter increments every clock (not every tick). When window pin `EDGE_PIN` shows the edge chosen by `EDGE_MODE` (0 off, 1 rising, 2 falling, 3 both), compared with its value one clock earlier, then `STAMP` = counter and the edge flag is set. In period mode (`EDGE_PERIOD` = 1) the counter restarts at 1 in the clock after the edge, so `STAMP` holds the exact number of clocks between two edges (saturating at 65535 is not provided: longer intervals wrap). `IN STAMP, n` reads it and clears the edge flag. If an edge and an `IN STAMP` happen in the same clock, the flag stays set.

### 6.6 Toolkit flags

These are the flags that `WAIT FLAG` (by index) and `JMP PIN` (through `JMP_SEL`) can test.

| WAIT FLAG index | JMP_SEL | Flag |
| --- | --- | --- |
| – | 0 | window pin `JMP_PIN` |
| 0 | 1 | `MATCH`: `((ISR XOR MATCH_VAL) AND MATCH_MASK) == 0` |
| 1 | 2 | `STUFF_SLOT`: run counter == `STUFF_LIMIT` and `STUFF_EN` (the next stream bit is a stuff bit) |
| 2 | 3 | `STUFF_ERR`: sticky stuff error |
| 3 | 4 | `EDGE`: edge flag |
| 4 | 5 | `CRC_ZERO`: CRC == 0 |
| 5 to 7 | 6, 7 | always 0 |

## 7. IRQ flags

There are 8 IRQ flags shared by the four engines and the host. In each clock, every engine and the host may set and clear flags. The new value is `(old AND NOT clears) OR sets`. A `WAIT 1 IRQ` that completes counts as a clear. The host's interrupt pin is the OR of the flags enabled in `IRQ_EN`.

## 8. Prefetch and timing guarantees

The engine keeps the current instruction in an instruction register. While executing it, the engine computes the next PC (wrap, jump, stall and delay included) and reads that instruction from memory in the same clock. As a result:

* Every instruction takes exactly 1 tick plus its delay plus any stall ticks, including taken jumps.
* `OUT PC` and `MOV PC` take their target from the data path. After one of them, the engine spends the next clock refetching and executes nothing in that clock. Delay counting is not affected. With divider 1.0 this adds one tick; with slower dividers it is usually hidden.
* `OUT EXEC` / `MOV EXEC` and host-forced instructions execute on the next tick; the PC does not advance on the tick that executes them.
* While an engine is disabled, a pending EXEC (normally one the host wrote to `INSTR`) executes on the next clock, without waiting for a tick. This is how the host sets pin levels, pin directions and the start PC (with a forced `JMP`) before enabling an engine, like `pio_sm_exec()` on a stopped RP2040 state machine.
* Wrap: after the instruction at local address `WRAP_TOP` completes without jumping, the PC becomes `WRAP_BOTTOM`.

## 9. Not in PIO, and what is left out

New: 16-bit data path, windows, position-independent programs, fractional divider on every engine, toolkit (CRC, stuffing, NRZI, timestamp, match), `JMP_SEL`, `WAIT FLAG`, `SET TCTL`, `IN CRC`, `IN STAMP`, `MOV CRC`.

Left out from PIO: FIFO joining, `MOV STATUS` on the RX level only through `STATUS_SEL`, `IN`/`OUT` shift counts above 16, `MOV` to/from FIFO slots (RP2350), side-set on pins outside the window.
