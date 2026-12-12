;
; SPDX-License-Identifier: BSD-3-Clause
;
; Instructions the host pushes through the i2c program's EXEC path to make
; START, STOP and repeated START conditions (pico-examples set_scl_sda, using
; PINS instead of PINDIRS for PEMU's open-drain GPIOs). Not loaded into
; instruction memory: the host takes the encoded words from here.
;   SET drives SDA (window pin 0), side-set drives SCL (window pin 1).

.program i2c_ctrl
.side_set 1 opt
    set pins, 0 side 0 [7] ; SCL = 0, SDA = 0
    set pins, 1 side 0 [7] ; SCL = 0, SDA = 1
    set pins, 0 side 1 [7] ; SCL = 1, SDA = 0
    set pins, 1 side 1 [7] ; SCL = 1, SDA = 1
