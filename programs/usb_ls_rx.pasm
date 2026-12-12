.program usb_ls_rx
; USB low-speed packet receiver (DATA packets) from a transceiver's RCV
; (differential receiver) output.
;
; WHAT IT SHOWS
;   NRZI decoding, destuffing (with stuff-error detection) and the CRC16
;   check run in the toolkit; the engine only samples and counts bits.
;
; HOST CONTRACT
;   Push M - 1, M = destuffed bits after the PID (payload + 16 CRC bits).
;   The engine pushes SYNC+PID as one word (0x80 | PID << 8), then the
;   payload and CRC LSB-first two bytes per word (autopush), the partial last
;   word (in its high byte), then the CRC register: 0x800D (the CRC16
;   residue in this unit's bit order) for a good packet.
;
; CONFIGURATION
;   IN pin 0 = RCV (1 = J), IN shifts right, autopush at 16, JMP_SEL = 2,
;   TOOLCFG / CRC registers as for usb_ls_tx.

.wrap_target
    pull block
    out x, 16
    set tctl, LINK_RESET | LINE_EN | STUFF_EN
    set y, 15
    wait 1 pin 0                ; idle J
    wait 0 pin 0 [1]            ; first K of SYNC, then toward mid-bit
sp:
    in pins, 1 [2]              ; t+0  SYNC and PID bits (NRZI decoded)
    set tctl, CRC_LOAD | CRC_EN | LINE_EN | STUFF_EN
    jmp y-- sp [3]              ; t+4
rbit:
    in pins, 1                  ; t+0  payload + CRC (decoded, destuffed, CRC-fed)
    jmp pin rstuff              ; t+1
rdec:
    jmp x-- rwait               ; t+2
    push                        ; partial last word
    mov isr, crc                ; CRC residue
    push
    set tctl, 0
.wrap
rwait:
    jmp rbit [4]
rstuff:
    nop [5]
    in pins, 1                  ; stuff bit: dropped, checked
    jmp rdec
