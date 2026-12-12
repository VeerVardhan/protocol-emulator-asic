.program pulse_capture
; Pulse-width / period capture with the edge timestamp unit.
;
; WHAT IT SHOWS
;   Measuring pulse widths with a plain PIO engine costs a counting loop and
;   limits resolution to a few clocks. Here the edge unit timestamps every
;   edge at full clock resolution in the background, and the program only
;   forwards the measurements: high and low widths alternate in the RX FIFO,
;   in clocks. Useful for IR remotes (NEC), PWM inputs, DHT11/22, 1-Wire
;   presence pulses, tachometers.
;
; CONFIGURATION
;   TOOLCFG: EDGE_PIN = the input's window pin, EDGE_PERIOD = 1.
;   EDGECTRL: EDGE_MODE = 3 (both edges). Autopush at 16.

.wrap_target
    wait 1 flag 3               ; EDGE flag (WAIT FLAG index 3)
    in stamp, 16                ; width of the interval that just ended; clears
                                ; the flag; autopush sends it to the host
.wrap
