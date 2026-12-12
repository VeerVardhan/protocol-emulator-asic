.program usb_ls_tx
; USB low-speed packet transmitter (DATA / handshake packets) for a
; VO/SE0-style USB transceiver (as on USB1T11A-class parts).
;
; WHAT IT SHOWS
;   NRZI line coding and bit stuffing (a 0 after six 1s) run in the toolkit,
;   and the CRC16 is computed on the fly and appended by the engine. Without
;   the toolkit each of these would need several instructions per bit.
;
; PINS (window)
;   pin 0 (OUT_BASE, SET_BASE)  VO: line level, 1 = J (idle), 0 = K
;   pin 1 (SET_BASE + 1)        SE0: forces both data lines low (EOP)
;
; HOST CONTRACT
;   Push N*8 - 1 (N = data payload bytes, N >= 1), then the word
;   0x80 | PID << 8 (SYNC then PID, LSB first), then the payload packed two
;   bytes per word, low byte first. The engine sends SYNC, PID, payload,
;   CRC16 and EOP (SE0, SE0, J).
;
; CONFIGURATION
;   OUT shifts right, autopull at 16, JMP_SEL = 2 (STUFF_SLOT), SET count 2,
;   TOOLCFG: CRC_LEN 16, LINE_MODE NRZI, STUFF_LIMIT 6, STUFF_MODE polarity,
;   STUFF_POL 1. CRC_POLY 0x8005, CRC_INIT 0xFFFF.
;
; TIMING
;   8 ticks per bit on every path (offsets from the OUT of the current bit).

.wrap_target
    set pins, 1                 ; idle J, SE0 off
    pull block                  ; payload bit count - 1
    out x, 16
    set tctl, CRC_LOAD | LINK_RESET | LINE_EN | STUFF_EN
                                ; line state = J, stuff counter cleared
    set y, 15                   ; 16 bits of SYNC + PID
; ---- SYNC and PID: NRZI coded and counted for stuffing. A stuff bit can
; ---- never fall inside or right after SYNC+PID (at most five 1s in a row),
; ---- so this loop needs no stuff check.
sp:
    out pins, 1 [2]             ; t+0
    set tctl, CRC_LOAD | CRC_EN | LINE_EN | STUFF_EN
                                ; t+3  harmless on every bit; after the last
                                ;      PID bit it starts the CRC at 0xFFFF
    jmp y-- sp [3]              ; t+4  falls through to the payload at t+8
; ---- payload: NRZI, stuffed, fed to the CRC16 ----------------------------------------
dbit:
    out pins, 1                 ; t+0
    jmp pin dstuff              ; t+1  STUFF_SLOT: the next bit is a stuff bit
ddec:
    jmp x-- dwait               ; t+2
    mov y, ~crc                 ; t+3  USB sends the CRC complemented ...
    mov osr, ::y                ; t+4  ... highest-order bit first (OUT shifts right)
    set x, 15 [2]               ; t+5  16 CRC bits, next bit at t+8
; ---- CRC16: NRZI, stuffed (feeding it to the CRC is harmless) --------------
cbit:
    out pins, 1                 ; t+0
    jmp pin cstuff              ; t+1
cdec:
    jmp x-- cwait               ; t+2
; ---- EOP: two bit times of SE0, then one of J ------------------------------------------
    set tctl, 0 [4]             ; t+3
    set pins, 2 [15]            ; t+8  SE0
    set pins, 1 [7]             ; J
.wrap
; ---- slot fillers -------------------------------------------------------------------------
dwait:
    jmp dbit [4]                ; t+3..t+7
dstuff:
    nop [5]                     ; t+2..t+7
    out pins, 1                 ; t+8  stuff 0 (NRZI: a transition), OSR untouched
    jmp ddec                    ; ddec at t+10 = new t+2
cwait:
    jmp cbit [4]
cstuff:
    nop [5]
    out pins, 1
    jmp cdec
