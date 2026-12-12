.program can_rx
; CAN 2.0A frame receiver using the PEMU link-layer toolkit.
;
; WHAT IT SHOWS
;   Destuffing and the CRC check happen in the toolkit: an IN in a stuff slot
;   drops the bit (and flags a stuff error if it has the wrong value), and
;   every data bit, including the received CRC, is fed to the CRC-15. A good
;   frame therefore leaves CRC == 0.
;
; HOST CONTRACT
;   Push one word M-1, where M = number of frame bits from SOF through the
;   last CRC bit (destuffed). The engine pushes the bits MSB-first, 16 per
;   word (autopush), then the partial last word, then the final CRC value
;   (0 for a good frame). TSTAT bit STUFF_ERR reports stuff violations.
;
; CONFIGURATION
;   IN pin 0 = CAN RX, IN shifts left, autopush at 16, JMP_SEL = 2,
;   TOOLCFG / CRC registers as for can_tx.
;
; TIMING
;   8 ticks per bit. The engine syncs on the SOF falling edge and samples
;   each bit about mid-way.

.wrap_target
    pull block                  ; expected bit count - 1
    out x, 16
    set tctl, CRC_LOAD | LINK_RESET | CRC_EN | STUFF_EN
    wait 1 pin 0                ; make sure the bus is idle (recessive) first
    wait 0 pin 0 [1]            ; SOF falling edge, then move toward mid-bit
rbit:
    in pins, 1                  ; t+0  sample (stream IN: destuff + CRC)
    jmp pin rstuff              ; t+1  STUFF_SLOT: the next bit is a stuff bit
rdec:
    jmp x-- rwait               ; t+2
    push                        ;      partial last word (bits right-aligned)
    mov isr, crc                ;      CRC residue: 0 for a good frame
    push
    set tctl, 0
.wrap
rwait:
    jmp rbit [4]                ; t+3..t+7
rstuff:
    nop [5]                     ; t+2..t+7
    in pins, 1                  ; t+8  stuff bit: dropped, checked
    jmp rdec                    ; t+9  -> rdec at t+10 (= new t+2)
