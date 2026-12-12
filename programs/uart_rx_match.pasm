.program uart_rx_match
; 8n1 UART receiver that keeps only frames whose byte matches MATCH_VAL under
; MATCH_MASK, e.g. an address filter for a multi-drop (RS-485) bus.
;
; WHAT IT SHOWS
;   The MATCH flag compares the ISR with a host-set pattern in hardware, so
;   filtering costs one JMP instead of a mask/compare sequence (which plain
;   PIO cannot do at all: it has no AND or compare-with-constant).
;
; CONFIGURATION
;   IN pin 0 = RX, IN shifts right (byte lands in ISR[15:8]), no autopush,
;   JMP_SEL = 1 (JMP PIN tests MATCH), MATCH_VAL / MATCH_MASK in the high byte.
;   8 ticks per bit, as uart_rx.

start:
    wait 0 pin 0                ; start bit
    set x, 7 [10]               ; to the middle of data bit 0
bitloop:
    in pins, 1                  ; sample data bit
    jmp x-- bitloop [6]         ; 8 bits, 8 ticks each
    jmp pin keep                ; MATCH: (ISR ^ MATCH_VAL) & MATCH_MASK == 0
    mov isr, null               ; no match: drop the byte
    wait 1 pin 0                ; stop bit / idle
    jmp start
keep:
    push                        ; matching byte to the host
    wait 1 pin 0
