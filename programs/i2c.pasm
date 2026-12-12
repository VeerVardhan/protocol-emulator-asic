;
; Copyright (c) 2020 Raspberry Pi (Trading) Ltd.  (original pico-examples i2c.pio)
; Copyright (c) 2026 VeerVardhan and team        (PEMU open-drain adaptation)
;
; SPDX-License-Identifier: BSD-3-Clause
;
; I2C controller, adapted from pico-examples. The only change: the RP2040
; version drives the bus with PINDIRS and needs the GPIO "OE invert" override,
; because PIO has no open-drain mode. PEMU GPIOs 0..7 have an open-drain mode
; (OD register), so this version writes PINS instead: 1 releases the line,
; 0 pulls it low. Every instruction otherwise matches the original.
;
; FIFO word format (16 bits, unchanged from the original):
;   [15:10] Instr count n: if n > 0 the next n+1 words are executed as instructions
;   [9]     Final: ignore a NAK on this byte
;   [8:1]   Data
;   [0]     NAK bit sent by us when reading (1 = NAK)
;
; Pins (window-relative): SDA = 0, SCL = 1.
;   OUT_BASE = SET_BASE = IN_BASE = JMP_PIN = 0 (SDA), SIDESET_BASE = 1 (SCL)
;   autopull, threshold 16, shift left; autopush, threshold 8, shift left.
;   Divider: 32 ticks per SCL period.

.program i2c
.side_set 1 opt

do_nack:
    jmp y-- entry_point        ; Continue if NAK was expected
    irq wait 0 rel             ; Otherwise stop, ask for help
do_byte:
    set x, 7                   ; Loop 8 times
bitloop:
    out pins, 1            [7] ; Serialise write data (all-ones if reading)
    nop             side 1 [2] ; SCL rising edge
    wait 1 pin, 1          [4] ; Allow clock to be stretched
    in pins, 1             [7] ; Sample read data in middle of SCL pulse
    jmp x-- bitloop side 0 [7] ; SCL falling edge
    out pins, 1            [7] ; On reads, we provide the ACK.
    nop             side 1 [7] ; SCL rising edge
    wait 1 pin, 1          [7] ; Allow clock to be stretched
    jmp pin do_nack side 0 [2] ; Test SDA for ACK/NAK, fall through if ACK
public entry_point:
.wrap_target
    out x, 6                   ; Unpack Instr count
    out y, 1                   ; Unpack the NAK ignore bit
    jmp !x do_byte             ; Instr == 0, this is a data record.
    out null, 32               ; Instr > 0, remainder of this OSR is invalid
do_exec:
    out exec, 16               ; Execute one instruction per FIFO word
    jmp x-- do_exec            ; Repeat n + 1 times
.wrap
