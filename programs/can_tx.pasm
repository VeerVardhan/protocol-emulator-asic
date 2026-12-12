.program can_tx
; CAN 2.0A frame transmitter using the PEMU link-layer toolkit.
;
; WHAT IT SHOWS
;   The toolkit does the two jobs that make CAN hard for a plain PIO engine:
;   bit stuffing (equal mode, a complement bit after 5 equal bits) and the
;   CRC-15 (poly 0x4599). The program only moves bits and keeps the bit slot.
;
; HOST CONTRACT
;   Push one word N-1, where N = number of frame bits from SOF through the
;   end of the data field, then those N bits MSB-first packed 16 per word
;   (the unused low bits of the last word are ignored).
;
; CONFIGURATION (see tools/tests/test_can_usb.py)
;   OUT pin 0 and SET pin 0 = CAN TX (to a transceiver), OUT shifts left,
;   autopull at 16, JMP_SEL = 2 (JMP PIN tests STUFF_SLOT),
;   TOOLCFG: CRC_LEN 15, CRC_ALIGN 1, STUFF_LIMIT 5, STUFF_MODE equal,
;   CRC_POLY 0x4599, CRC_INIT 0.
;
; TIMING
;   Every bit (data, stuff or CRC) lasts exactly 8 engine ticks. Each path
;   below is annotated with its tick offset from the OUT that started the
;   current bit (t), so the slot stays constant whichever branch is taken.

.wrap_target
    set pins, 1                 ; idle and inter-frame: recessive
    pull block                  ; wait for a frame: bit count - 1
    out x, 16                   ; x = N - 1 (empties the OSR: next OUT autopulls)
    set tctl, CRC_LOAD | LINK_RESET | CRC_EN | STUFF_EN
                                ; CRC = 0, stuff counter cleared, stream on
; ---- data bits: SOF .. end of data field, fed to CRC and stuffed --------------
dbit:
    out pins, 1                 ; t+0  data bit (stream OUT: CRC + stuff counter)
    jmp pin dstuff              ; t+1  STUFF_SLOT: the next bit must be a stuff bit
ddec:
    jmp x-- dwait               ; t+2  more data bits?
    mov osr, crc                ; t+3  data done: CRC-15 left-aligned into the OSR
    set tctl, STUFF_EN          ; t+4  CRC bits are stuffed but not fed to the CRC
    set x, 14 [2]               ; t+5  15 CRC bits; delay keeps the 8-tick slot
; ---- CRC sequence: 15 bits, stuffed ------------------------------------------------
cbit:
    out pins, 1                 ; t+0
    jmp pin cstuff              ; t+1
cdec:
    jmp x-- cwait               ; t+2
; ---- CRC delimiter, ACK slot, ACK delimiter, EOF, intermission (recessive) -----
    set tctl, 0 [4]             ; t+3  stream off (no stuffing after the CRC)
    set pins, 1                 ; t+8  CRC delimiter starts
    set y, 11 [6]               ; 12 more bit times of recessive
eof:
    jmp y-- eof [7]
.wrap
; ---- slot fillers, out of the main flow ---------------------------------------------
dwait:
    jmp dbit [4]                ; t+3..t+7, next bit at t+8
dstuff:
    nop [5]                     ; t+2..t+7
    out pins, 1                 ; t+8  stuff slot: sends the complement, OSR untouched
    jmp ddec                    ; t+9  then continue at ddec on t+10 (= new t+2)
cwait:
    jmp cbit [4]
cstuff:
    nop [5]
    out pins, 1
    jmp cdec
