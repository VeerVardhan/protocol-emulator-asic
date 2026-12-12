# Feasibility study (Dec 12, 2026)

Synthesis experiments that sized the architecture before the RTL was written.
Write-up: "Hardware feasibility of the proposed innovations" (project doc).

* `rtl/engine.v`: the guide's teaching PIO core, parameterised (data width, pins, FIFO depth).
* `rtl/engine_pf.v`: the same engine with the prefetch stage.
* `rtl/blocks.v`: CRC, bit stuffer, NRZI, edge capture, match, pin combiner, host SPI, memories.
* `tb/tb_prefetch_lockstep.v`: proves engine_pf.v is cycle-identical to engine.v on random programs.
* `synth.sh`: Yosys + IHP SG13G2 liberty area, OpenSTA timing (see the script header).

These files are not part of the chip; `src/` is.
