/*
 * pemu_engine.v -- one PEMU protocol engine (see docs/isa.md).
 *
 * Copyright (c) 2026 VeerVardhan and team
 * SPDX-License-Identifier: Apache-2.0
 *
 * WHAT THIS IS
 *   A PIO-style programmable state machine with a 16-bit data path, an 8-pin
 *   window, two 4-deep FIFOs, a 16.8 fractional clock divider, a prefetch
 *   stage and the "link-layer toolkit" (CRC, bit stuffing, NRZI, edge
 *   timestamp, pattern match).
 *
 * HOW THE CODE IS ORGANISED
 *   The module is written as "one combinational next-state block + one
 *   register block". Every architectural register X has a twin X_n computed
 *   in the big always @* block; the clocked block only copies X_n into X.
 *   This mirrors the golden model (tools/pemu/model.py), which computes the
 *   next state of the engine from the current state in one function, so a
 *   mismatch between RTL and model can be traced line by line.
 *
 * TIMING STRUCTURE (prefetch)
 *   'ir' always holds the instruction at the current PC. While it executes,
 *   the block computes pc_n (wrap, jump, stall and delay included) and drives
 *   fetch_addr = PROGBASE + pc_n to the instruction memory, so the next
 *   instruction is in 'ir' at the next clock edge. Taken jumps therefore cost
 *   no extra cycle. Only OUT PC / MOV PC, whose target comes from the data
 *   path, take one "refetch" clock, so that the slow data path never feeds
 *   the memory address.
 */
`default_nettype none

module pemu_engine #(
    parameter [1:0] ENGINE_ID = 2'd0     // used by relative IRQ indices
) (
    input  wire        clk,
    input  wire        rst,              // synchronous, active high: full reset
    // ---------------- control strobes from the host (CTRL register) --------
    input  wire        en,               // engine runs (divider produces ticks)
    input  wire        restart,          // clear internal state (not pins/FIFOs)
    input  wire        div_restart,      // restart the clock divider phase
    input  wire        flush,            // empty both FIFOs
    // ---------------- configuration (from the register file) ---------------
    input  wire [15:0] clkdiv_int,       // 0 means 65536
    input  wire [7:0]  clkdiv_frac,
    input  wire [4:0]  wrap_bottom,
    input  wire [4:0]  wrap_top,
    input  wire        side_en,
    input  wire        side_pindir,
    input  wire [2:0]  jmp_sel,
    input  wire        status_sel,
    input  wire        autopush,
    input  wire        autopull,
    input  wire        in_shiftdir,      // 1 = shift right
    input  wire        out_shiftdir,     // 1 = shift right
    input  wire [3:0]  push_thresh,      // 0 means 16
    input  wire [3:0]  pull_thresh,      // 0 means 16
    input  wire [2:0]  status_n,
    input  wire [2:0]  out_base,
    input  wire [3:0]  out_count,
    input  wire [2:0]  set_base,
    input  wire [2:0]  set_count,
    input  wire [2:0]  sideset_base,
    input  wire [2:0]  sideset_count,
    input  wire [2:0]  in_base,
    input  wire [2:0]  jmp_pin,
    input  wire [5:0]  progbase,
    input  wire [3:0]  crc_len_m1,       // CRC length minus 1
    input  wire        crc_align,        // 1 = left-align CRC on read
    input  wire [1:0]  line_mode,        // 1 NRZI, 2 NRZI-1
    input  wire [2:0]  stuff_limit,      // 0 means 8
    input  wire        stuff_mode,       // 0 polarity, 1 equal bits
    input  wire        stuff_pol,
    input  wire [2:0]  edge_pin,
    input  wire        edge_period,
    input  wire [1:0]  edge_mode,
    input  wire [15:0] crc_poly,
    input  wire [15:0] crc_init,
    input  wire [15:0] match_val,
    input  wire [15:0] match_mask,
    // ---------------- instruction memory (prefetch port) -------------------
    output wire [5:0]  fetch_addr,       // physical address read this clock
    input  wire [15:0] imem_rdata,       // = imem[fetch_addr], combinational
    // ---------------- host side: forced instruction and FIFOs --------------
    input  wire        force_valid,      // host wrote INSTR
    input  wire [15:0] force_instr,
    input  wire        tx_push,          // host writes the FIFO register
    input  wire [15:0] tx_wdata,
    input  wire        rx_pop,           // host reads the FIFO register
    output wire [15:0] rx_rdata,         // head of the RX FIFO (0 when empty)
    output wire [2:0]  tx_level,
    output wire [2:0]  rx_level,
    // ---------------- pins ---------------------------------------------------
    input  wire [7:0]  win_in,           // synchronised window inputs
    input  wire [31:0] gpio_in,          // all GPIOs, for WAIT GPIO
    output reg  [7:0]  pins_out,         // window-relative output values
    output reg  [7:0]  pins_oe,          // window-relative output enables
    // ---------------- shared IRQ flags ---------------------------------------
    input  wire [7:0]  irq_flags,
    output reg  [7:0]  irq_set,
    output reg  [7:0]  irq_clr,
    // ---------------- status ---------------------------------------------------
    output wire [4:0]  pc_out,
    output wire [7:0]  tstat             // toolkit flags + TCTL levels for TSTAT
);

    // =====================================================================
    // Architectural state (one register per line of docs/isa.md section 2)
    // =====================================================================
    reg [4:0]  pc;                       // local PC of the instruction in ir
    reg [15:0] ir;                       // prefetched instruction register
    reg        refetch;                  // one-clock bubble after OUT/MOV PC
    reg [15:0] x, y, isr, osr;
    reg [4:0]  isr_cnt, osr_cnt;         // 0..16
    reg [4:0]  delay_cnt;
    reg        exec_pend;                // ir holds an EXEC'd instruction, not imem[pc]
    reg        irq_hold;                 // IRQ SET+WAIT is waiting
    reg [15:0] div_cnt;
    reg [7:0]  div_acc;
    reg        tick_ge;                  // div_cnt >= period - 1, precomputed
    // FIFOs: 4 entries each, read/write pointers and a level counter
    reg [15:0] txf [0:3];
    reg [15:0] rxf [0:3];
    reg [1:0]  tx_rd, tx_wr, rx_rd, rx_wr;
    reg [2:0]  tx_lvl, rx_lvl;
    // Link-layer toolkit
    reg [15:0] crc;
    reg        crc_en, stuff_en, line_en; // TCTL level bits
    reg [3:0]  run;                       // run counter of the stuffer
    reg        last_bit;                  // last stream bit (for equal mode)
    reg        stuff_err;                 // sticky stuff error
    reg        line_st;                   // current NRZI line level
    // Edge timestamp unit
    reg [15:0] edge_ctr, stamp;
    reg        edge_flag, edge_prev;

    // =====================================================================
    // Small helpers (pure functions, used by the next-state block)
    // =====================================================================
    // Mask with the low n bits set, n = 0..16.
    function [15:0] lomask(input [4:0] n);
        lomask = (n >= 5'd16) ? 16'hFFFF : ((16'd1 << n) - 16'd1);
    endfunction
    // 16-bit bit reverse for MOV '::'.
    function [15:0] bitrev(input [15:0] v);
        integer k;
        begin for (k = 0; k < 16; k = k + 1) bitrev[k] = v[15-k]; end
    endfunction
    // Rotate the 8-bit window right by s, so that bit 0 is window pin s.
    function [7:0] rotr8(input [7:0] v, input [2:0] s);
        rotr8 = (v >> s) | (v << (4'd8 - {1'b0, s}));
    endfunction
    // One serial CRC step (docs/isa.md 6.4), result masked to the CRC length.
    function [15:0] crc_step(input [15:0] c, input d, input [15:0] poly,
                             input [3:0] lm1);
        reg fb;
        begin
            fb       = c[lm1] ^ d;
            crc_step = ((c << 1) ^ (fb ? poly : 16'd0)) & lomask({1'b0, lm1} + 5'd1);
        end
    endfunction

    // =====================================================================
    // Derived, purely combinational values
    // =====================================================================
    wire [4:0]  crc_len    = {1'b0, crc_len_m1} + 5'd1;
    wire [15:0] crc_mask   = lomask(crc_len);
    // CRC as seen by IN CRC / MOV src CRC: right- or left-aligned.
    wire [15:0] crc_read   = crc_align ? (crc << (5'd16 - crc_len)) : crc;
    wire [4:0]  push_thr   = (push_thresh == 4'd0) ? 5'd16 : {1'b0, push_thresh};
    wire [4:0]  pull_thr   = (pull_thresh == 4'd0) ? 5'd16 : {1'b0, pull_thresh};
    wire [3:0]  stuff_lim  = (stuff_limit == 3'd0) ? 4'd8 : {1'b0, stuff_limit};
    wire        tx_empty   = (tx_lvl == 3'd0);
    wire        tx_full    = (tx_lvl == 3'd4);
    wire        rx_empty   = (rx_lvl == 3'd0);
    wire        rx_full    = (rx_lvl == 3'd4);
    wire [7:0]  win_rot    = rotr8(win_in, in_base);     // IN PINS / WAIT PIN view
    wire        stuff_slot = stuff_en && (run == stuff_lim);

    // Toolkit flags, indexed as in docs/isa.md 6.6 (WAIT FLAG index).
    wire [7:0]  tflags = {3'b000,
                          (crc == 16'd0),                                   // 4 CRC_ZERO
                          edge_flag,                                        // 3 EDGE
                          stuff_err,                                        // 2 STUFF_ERR
                          stuff_slot,                                       // 1 STUFF_SLOT
                          (((isr ^ match_val) & match_mask) == 16'd0)};     // 0 MATCH
    // JMP PIN condition: JMP_SEL 0 is the raw window pin, k > 0 is flag k-1.
    wire        jmp_cond = (jmp_sel == 3'd0) ? win_in[jmp_pin] : tflags[jmp_sel - 3'd1];

    // Clock divider: does this clock produce a tick?
    // The comparison "div_cnt >= period - 1" is computed one clock ahead
    // (tick_ge, see the register block) because it is a long carry chain and
    // 'tick' gates every instruction: computing it here would put the chain
    // at the start of the critical path.
    wire [8:0]  acc_sum  = {1'b0, div_acc} + {1'b0, clkdiv_frac};
    wire        tick     = en && tick_ge;

    // An instruction is evaluated on a tick with no pending delay or refetch.
    // While the engine is disabled, a pending EXEC (from the host's INSTR
    // register) runs on the next clock instead, like pio_sm_exec() on a
    // stopped RP2040 state machine: this is how the host sets up pins and the
    // start PC before enabling an engine.
    wire        exec_now = !restart &&
                           ((tick && (delay_cnt == 5'd0) && !refetch) || (!en && exec_pend));

    // ---------------- instruction decode ----------------------------------
    // The instruction register holds either the prefetched imem[pc] or an
    // EXEC'd instruction (OUT/MOV EXEC, host INSTR), so decode never needs a
    // multiplexer in front of it.
    wire [15:0] ins   = ir;
    wire [2:0]  opc   = ins[15:13];
    wire [4:0]  dsf   = ins[12:8];
    wire [2:0]  f1    = ins[7:5];
    wire [4:0]  f2    = ins[4:0];
    wire [4:0]  nbits = (f2 == 5'd0 || f2 > 5'd16) ? 5'd16 : f2;
    // Split the delay/side-set field.
    wire [2:0]  ss       = (sideset_count > 3'd5) ? 3'd5 : sideset_count;
    wire [4:0]  dly      = dsf & ((5'd1 << (3'd5 - ss)) - 5'd1);
    wire [4:0]  ss_raw   = dsf >> (3'd5 - ss);
    wire        ss_do    = (ss != 3'd0) && (!side_en || ss_raw[ss - 3'd1]);
    wire [2:0]  ss_n     = side_en ? ss - 3'd1 : ss;
    // IRQ index with the optional relative offset (bit 4).
    wire [2:0]  irq_idx  = f2[4] ? {f2[2], f2[1:0] + ENGINE_ID} : f2[2:0];
    // Stream IN/OUT: single-bit pin transfer with any toolkit feature enabled.
    wire        tool_any   = crc_en | stuff_en | line_en;
    wire        stream_in  = (opc == 3'b010) && (f1 == 3'd0) && (nbits == 5'd1) && tool_any;
    wire        stream_out = (opc == 3'b011) && (f1 == 3'd0) && (nbits == 5'd1) && tool_any;

    // =====================================================================
    // Next-state block
    // =====================================================================
    reg [4:0]  pc_n;          // next local PC, also drives the fetch address
    reg [4:0]  pc_reg_n;      // value stored in pc (differs on a redirect)
    reg        refetch_n;
    reg [15:0] x_n, y_n, isr_n, osr_n, exec_val, crc_n;
    reg        exec_load;     // load exec_val into ir at the clock edge
    reg [4:0]  isr_cnt_n, osr_cnt_n, delay_n;
    reg        exec_pend_n, irq_hold_n;
    reg [7:0]  pins_out_n, pins_oe_n;
    reg        crc_en_n, stuff_en_n, line_en_n, last_n, err_n, line_n;
    reg [3:0]  run_n;
    reg        do_push, do_pop, stamp_rd;
    reg [15:0] push_val;
    reg [15:0] div_cnt_n;
    reg [7:0]  div_acc_n;

    // Scratch variables of the execute step
    reg        stall, jump, redirect, complete;
    reg [4:0]  jtarget;
    reg [15:0] src, data, sh;
    reg [4:0]  k, cnt_new;
    reg        b, r, lvl, sbit;
    integer    i;

    always @* begin
        // ---------- default: everything keeps its value ------------------
        x_n = x; y_n = y; isr_n = isr; osr_n = osr;
        isr_cnt_n = isr_cnt; osr_cnt_n = osr_cnt;
        exec_val = ir; exec_load = 1'b0; exec_pend_n = exec_pend;
        irq_hold_n = irq_hold; refetch_n = 1'b0;
        pins_out_n = pins_out; pins_oe_n = pins_oe;
        crc_n = crc; crc_en_n = crc_en; stuff_en_n = stuff_en; line_en_n = line_en;
        run_n = run; last_n = last_bit; err_n = stuff_err; line_n = line_st;
        do_push = 1'b0; do_pop = 1'b0; push_val = 16'd0; stamp_rd = 1'b0;
        irq_set = 8'd0; irq_clr = 8'd0;
        stall = 1'b0; jump = 1'b0; redirect = 1'b0; jtarget = f2;
        src = 16'd0; data = 16'd0; sh = 16'd0; k = 5'd0; cnt_new = 5'd0;
        b = 1'b0; r = 1'b0; lvl = 1'b0; sbit = 1'b0;

        // ---------- delay countdown (runs on ticks, even during refetch) --
        delay_n = (tick && delay_cnt != 5'd0) ? delay_cnt - 5'd1 : delay_cnt;

        // ---------- clock divider -----------------------------------------
        if (tick) begin
            div_cnt_n = 16'd0;
            div_acc_n = acc_sum[7:0];
        end else if (en) begin
            div_cnt_n = div_cnt + 16'd1;
            div_acc_n = div_acc;
        end else begin
            div_cnt_n = div_cnt;
            div_acc_n = div_acc;
        end

        // ---------- execute one instruction -------------------------------
        if (exec_now) begin
            case (opc)
            // ------------------------------------------------ JMP
            3'b000: begin
                case (f1)
                3'd0: jump = 1'b1;
                3'd1: jump = (x == 16'd0);
                3'd2: begin jump = (x != 16'd0); x_n = x - 16'd1; end
                3'd3: jump = (y == 16'd0);
                3'd4: begin jump = (y != 16'd0); y_n = y - 16'd1; end
                3'd5: jump = (x != y);
                3'd6: jump = jmp_cond;
                3'd7: jump = (osr_cnt < pull_thr);
                endcase
            end
            // ------------------------------------------------ WAIT
            3'b001: begin
                case (f1[1:0])
                2'd0: stall = (gpio_in[f2]      != f1[2]);
                2'd1: stall = (win_rot[f2[2:0]] != f1[2]);
                2'd2: begin
                    stall = (irq_flags[irq_idx] != f1[2]);
                    if (!stall && f1[2]) irq_clr[irq_idx] = 1'b1;   // WAIT 1 IRQ clears
                end
                2'd3: stall = (tflags[f2[2:0]]  != f1[2]);
                endcase
            end
            // ------------------------------------------------ IN
            3'b010: begin
                if (stream_in) begin
                    // Stream IN: decode the line, then drop or keep the bit.
                    r = win_rot[0];
                    if (line_en && line_mode == 2'd1)      b = (r == line_st);
                    else if (line_en && line_mode == 2'd2) b = (r != line_st);
                    else                                   b = r;
                end
                if (stream_in && stuff_slot) begin
                    // Stuff bit: dropped. Flag an error if it has the wrong value.
                    sbit = stuff_mode ? ~last_bit : ~stuff_pol;
                    if (b != sbit) err_n = 1'b1;
                    run_n  = stuff_mode ? 4'd1 : {3'd0, (b == stuff_pol)};
                    last_n = b;
                    if (line_en) line_n = r;
                end else begin
                    // Normal IN (a data stream bit is a 1-bit IN of 'b').
                    case (f1)
                    3'd0: src = stream_in ? {15'd0, b} : {8'd0, win_rot};
                    3'd1: src = x;
                    3'd2: src = y;
                    3'd4: src = crc_read;
                    3'd5: src = stamp;
                    3'd6: src = isr;
                    3'd7: src = osr;
                    default: src = 16'd0;
                    endcase
                    src     = src & lomask(nbits);
                    cnt_new = ({1'b0, isr_cnt} + {1'b0, nbits} > 6'd16) ? 5'd16 : isr_cnt + nbits;
                    if (nbits == 5'd16)  sh = src;
                    else if (in_shiftdir) sh = (isr >> nbits) | (src << (5'd16 - nbits));
                    else                  sh = (isr << nbits) | src;
                    if (autopush && cnt_new >= push_thr && rx_full) begin
                        stall = 1'b1;                       // wait for FIFO space
                    end else begin
                        if (autopush && cnt_new >= push_thr) begin
                            do_push = 1'b1; push_val = sh;
                            isr_n = 16'd0; isr_cnt_n = 5'd0;
                        end else begin
                            isr_n = sh; isr_cnt_n = cnt_new;
                        end
                        if (f1 == 3'd5) stamp_rd = 1'b1;    // reading STAMP clears EDGE
                        if (stream_in) begin
                            if (stuff_en) begin
                                run_n  = stuff_mode ? ((b == last_bit) ? run + 4'd1 : 4'd1)
                                                    : ((b == stuff_pol) ? run + 4'd1 : 4'd0);
                                last_n = b;
                            end
                            if (crc_en)  crc_n  = crc_step(crc, b, crc_poly, crc_len_m1);
                            if (line_en) line_n = r;
                        end
                    end
                end
            end
            // ------------------------------------------------ OUT
            3'b011: begin
                if (stream_out && stuff_slot) begin
                    // Stuff slot: send the stuff bit, leave the OSR alone.
                    sbit   = stuff_mode ? ~last_bit : ~stuff_pol;
                    run_n  = stuff_mode ? 4'd1 : 4'd0;
                    last_n = sbit;
                    lvl    = sbit;
                    if (line_en && line_mode == 2'd1)      lvl = sbit ? line_st : ~line_st;
                    else if (line_en && line_mode == 2'd2) lvl = sbit ? ~line_st : line_st;
                    if (line_en) line_n = lvl;
                    pins_out_n[out_base] = lvl;
                end else begin
                    src = osr; k = osr_cnt;
                    if (autopull && osr_cnt >= pull_thr) begin
                        if (tx_empty) stall = 1'b1;          // wait for host data
                        else begin src = txf[tx_rd]; k = 5'd0; do_pop = 1'b1; end
                    end
                    if (!stall) begin
                        if (out_shiftdir) begin
                            data = src & lomask(nbits);
                            sh   = (nbits == 5'd16) ? 16'd0 : (src >> nbits);
                        end else begin
                            data = (nbits == 5'd16) ? src : (src >> (5'd16 - nbits));
                            sh   = (nbits == 5'd16) ? 16'd0 : (src << nbits);
                        end
                        osr_n     = sh;
                        osr_cnt_n = ({1'b0, k} + {1'b0, nbits} > 6'd16) ? 5'd16 : k + nbits;
                        if (stream_out) begin
                            // Data stream bit: count it, CRC it, line-code it.
                            b = data[0];
                            if (stuff_en) begin
                                run_n  = stuff_mode ? ((b == last_bit) ? run + 4'd1 : 4'd1)
                                                    : ((b == stuff_pol) ? run + 4'd1 : 4'd0);
                                last_n = b;
                            end
                            if (crc_en) crc_n = crc_step(crc, b, crc_poly, crc_len_m1);
                            lvl = b;
                            if (line_en && line_mode == 2'd1)      lvl = b ? line_st : ~line_st;
                            else if (line_en && line_mode == 2'd2) lvl = b ? ~line_st : line_st;
                            if (line_en) line_n = lvl;
                            pins_out_n[out_base] = lvl;
                        end else begin
                            case (f1)
                            3'd0: for (i = 0; i < 8; i = i + 1)
                                      if (i < out_count) pins_out_n[(out_base + i) % 8] = data[i];
                            3'd1: x_n = data;
                            3'd2: y_n = data;
                            3'd3: ;
                            3'd4: for (i = 0; i < 8; i = i + 1)
                                      if (i < out_count) pins_oe_n[(out_base + i) % 8] = data[i];
                            3'd5: begin redirect = 1'b1; jtarget = data[4:0]; end
                            3'd6: begin isr_n = data; isr_cnt_n = nbits; end
                            3'd7: begin exec_val = data; end
                            endcase
                        end
                    end
                end
            end
            // ------------------------------------------------ PUSH / PULL
            3'b100: begin
                if (!f1[2]) begin                                   // PUSH
                    if (f1[1] && isr_cnt < push_thr) ;              // IfFull: not yet
                    else if (rx_full) begin
                        if (f1[0]) stall = 1'b1;                    // Block
                        else begin isr_n = 16'd0; isr_cnt_n = 5'd0; end
                    end else begin
                        do_push = 1'b1; push_val = isr;
                        isr_n = 16'd0; isr_cnt_n = 5'd0;
                    end
                end else begin                                      // PULL
                    if (f1[1] && osr_cnt < pull_thr) ;              // IfEmpty: not yet
                    else if (tx_empty) begin
                        if (f1[0]) stall = 1'b1;                    // Block
                        else begin osr_n = x; osr_cnt_n = 5'd0; end // NoBlock: OSR = X
                    end else begin
                        osr_n = txf[tx_rd]; osr_cnt_n = 5'd0; do_pop = 1'b1;
                    end
                end
            end
            // ------------------------------------------------ MOV
            3'b101: begin
                case (f2[2:0])
                3'd0: src = {8'd0, win_rot};
                3'd1: src = x;
                3'd2: src = y;
                3'd3: src = 16'd0;
                3'd4: src = crc_read;
                3'd5: src = (((status_sel ? rx_lvl : tx_lvl) < status_n) ? 16'hFFFF : 16'd0);
                3'd6: src = isr;
                3'd7: src = osr;
                endcase
                case (f2[4:3])
                2'd1: src = ~src;
                2'd2: src = bitrev(src);
                default: ;
                endcase
                case (f1)
                3'd0: for (i = 0; i < 8; i = i + 1)
                          if (i < out_count) pins_out_n[(out_base + i) % 8] = src[i];
                3'd1: x_n = src;
                3'd2: y_n = src;
                3'd3: crc_n = src & crc_mask;
                3'd4: exec_val = src;
                3'd5: begin redirect = 1'b1; jtarget = src[4:0]; end
                3'd6: begin isr_n = src; isr_cnt_n = 5'd0; end
                3'd7: begin osr_n = src; osr_cnt_n = 5'd0; end
                endcase
            end
            // ------------------------------------------------ IRQ
            3'b110: begin
                if (f1[1]) irq_clr[irq_idx] = 1'b1;                 // Clear
                else if (!irq_hold) begin
                    irq_set[irq_idx] = 1'b1;                        // Set
                    if (f1[0]) begin irq_hold_n = 1'b1; stall = 1'b1; end
                end else begin                                      // waiting
                    if (irq_flags[irq_idx]) stall = 1'b1;
                    else irq_hold_n = 1'b0;
                end
            end
            // ------------------------------------------------ SET
            3'b111: begin
                case (f1)
                3'd0: for (i = 0; i < 5; i = i + 1)
                          if (i < set_count) pins_out_n[(set_base + i) % 8] = f2[i];
                3'd1: x_n = {11'd0, f2};
                3'd2: y_n = {11'd0, f2};
                3'd4: for (i = 0; i < 5; i = i + 1)
                          if (i < set_count) pins_oe_n[(set_base + i) % 8] = f2[i];
                3'd5: begin                                         // TCTL
                    crc_en_n = f2[0]; stuff_en_n = f2[1]; line_en_n = f2[2];
                    if (f2[3]) crc_n = crc_init & crc_mask;
                    if (f2[4]) begin run_n = 4'd0; last_n = 1'b1; err_n = 1'b0; line_n = 1'b1; end
                end
                default: ;
                endcase
            end
            endcase

            // ---------- side-set: applied on every evaluated tick, wins over
            //            the instruction's own pin writes
            if (ss_do) for (i = 0; i < 5; i = i + 1)
                if (i < ss_n) begin
                    if (side_pindir) pins_oe_n [(sideset_base + i) % 8] = ss_raw[i];
                    else             pins_out_n[(sideset_base + i) % 8] = ss_raw[i];
                end

            // ---------- completion: delay, EXEC, PC --------------------------
            complete = !stall;
            if (complete) begin
                // EXEC-type instructions ignore their delay and arm exec_pend.
                if ((opc == 3'b011 && f1 == 3'd7 && !stream_out) || (opc == 3'b101 && f1 == 3'd4)) begin
                    delay_n = 5'd0; exec_pend_n = 1'b1; exec_load = 1'b1;
                end else begin
                    delay_n = dly;  exec_pend_n = 1'b0;
                end
            end
        end else begin
            complete = 1'b0;
        end

        // ---------- next PC (drives the prefetch address) -------------------
        if (!complete || redirect) pc_n = pc;          // hold, or bubble
        else if (jump)              pc_n = jtarget;
        else if (exec_pend)         pc_n = pc;         // an EXEC'd instruction
        else if (pc == wrap_top)    pc_n = wrap_bottom;
        else                        pc_n = pc + 5'd1;
        pc_reg_n  = (complete && redirect) ? jtarget : pc_n;
        refetch_n = complete && redirect;

        // ---------- host forced instruction overrides EXEC state ----------
        if (force_valid) begin exec_pend_n = 1'b1; exec_val = force_instr; exec_load = 1'b1; end
    end

    // Prefetch address: on restart fetch local 0, during a refetch the
    // redirected PC, otherwise the computed next PC.
    assign fetch_addr = progbase + {1'b0, (restart ? 5'd0 : (refetch ? pc : pc_n))};

    // Next divider state including reset / DIV_RESTART / RESTART, and the
    // tick comparison for that state (uses the configuration of this clock).
    wire [15:0] dcn = (rst || div_restart) ? 16'd0 : (restart ? div_cnt : div_cnt_n);
    wire [7:0]  dan = (rst || div_restart) ? 8'd0  : (restart ? div_acc : div_acc_n);
    wire [8:0]  acc_sum_n = {1'b0, dan} + {1'b0, clkdiv_frac};
    wire [16:0] period_n  = ((clkdiv_int == 16'd0) ? 17'd65536 : {1'b0, clkdiv_int})
                            + {16'd0, acc_sum_n[8]};
    wire        tick_ge_n = ({1'b0, dcn} >= period_n - 17'd1);

    // =====================================================================
    // Register block
    // =====================================================================
    wire edge_now_v = win_in[edge_pin];
    wire edge_hit = (edge_mode == 2'd1 &&  edge_now_v && !edge_prev) ||
                    (edge_mode == 2'd2 && !edge_now_v &&  edge_prev) ||
                    (edge_mode == 2'd3 && (edge_now_v ^ edge_prev));
    wire host_push = tx_push && !tx_full;
    wire host_pop  = rx_pop  && !rx_empty;

    always @(posedge clk) begin
        if (rst || restart) begin
            // ---- engine-internal state: cleared by reset and by RESTART ----
            pc <= 5'd0; refetch <= 1'b0;
            x <= 16'd0; y <= 16'd0; isr <= 16'd0; osr <= 16'd0;
            isr_cnt <= 5'd0; osr_cnt <= 5'd16; delay_cnt <= 5'd0;
            exec_pend <= 1'b0; irq_hold <= 1'b0;
            crc <= crc_init & crc_mask; crc_en <= 1'b0; stuff_en <= 1'b0; line_en <= 1'b0;
            run <= 4'd0; last_bit <= 1'b1; stuff_err <= 1'b0; line_st <= 1'b1;
            edge_ctr <= 16'd0; stamp <= 16'd0; edge_flag <= 1'b0; edge_prev <= 1'b0;
        end else begin
            pc <= pc_reg_n; refetch <= refetch_n;
            x <= x_n; y <= y_n; isr <= isr_n; osr <= osr_n;
            isr_cnt <= isr_cnt_n; osr_cnt <= osr_cnt_n; delay_cnt <= delay_n;
            exec_pend <= exec_pend_n; irq_hold <= irq_hold_n;
            crc <= crc_n; crc_en <= crc_en_n; stuff_en <= stuff_en_n; line_en <= line_en_n;
            run <= run_n; last_bit <= last_n; stuff_err <= err_n; line_st <= line_n;
            // ---- edge timestamp unit: counts every clock --------------------
            edge_prev <= edge_now_v;
            if (edge_hit) begin
                stamp     <= edge_ctr;
                edge_flag <= 1'b1;
                edge_ctr  <= edge_period ? 16'd1 : edge_ctr + 16'd1;  // period: this clock counts as 1 of the next interval
            end else begin
                edge_ctr  <= edge_ctr + 16'd1;
                if (stamp_rd) edge_flag <= 1'b0;
            end
        end

        // ---- instruction register: an EXEC'd instruction, the same EXEC'd
        //      instruction while it is still pending, or the prefetched word
        if (rst || restart)     ir <= imem_rdata;
        else if (exec_load)     ir <= exec_val;
        else if (exec_pend_n)   ir <= ir;
        else                    ir <= imem_rdata;

        // ---- pins: kept on RESTART, cleared only by reset --------------------
        if (rst) begin pins_out <= 8'd0; pins_oe <= 8'd0; end
        else if (!restart) begin pins_out <= pins_out_n; pins_oe <= pins_oe_n; end

        // ---- clock divider: reset by reset or DIV_RESTART --------------------
        div_cnt <= dcn;
        div_acc <= dan;
        tick_ge <= tick_ge_n;

        // ---- FIFOs: host side and engine side in the same clock -------------
        if (rst || flush) begin
            tx_rd <= 2'd0; tx_wr <= 2'd0; tx_lvl <= 3'd0;
            rx_rd <= 2'd0; rx_wr <= 2'd0; rx_lvl <= 3'd0;
        end else begin
            if (host_push) begin txf[tx_wr] <= tx_wdata; tx_wr <= tx_wr + 2'd1; end
            if (do_pop && !restart) tx_rd <= tx_rd + 2'd1;
            tx_lvl <= tx_lvl + {2'd0, host_push} - {2'd0, do_pop && !restart};
            if (do_push && !restart) begin rxf[rx_wr] <= push_val; rx_wr <= rx_wr + 2'd1; end
            if (host_pop) rx_rd <= rx_rd + 2'd1;
            rx_lvl <= rx_lvl + {2'd0, do_push && !restart} - {2'd0, host_pop};
        end
    end

    // =====================================================================
    // Outputs
    // =====================================================================
    assign rx_rdata = rx_empty ? 16'd0 : rxf[rx_rd];
    assign tx_level = tx_lvl;
    assign rx_level = rx_lvl;
    assign pc_out   = pc;
    assign tstat    = {line_en, stuff_en, crc_en, tflags[4:0]};

endmodule
`default_nettype wire
