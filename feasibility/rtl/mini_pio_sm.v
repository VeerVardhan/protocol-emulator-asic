`timescale 1ns/1ps
// =====================================================================
// mini_pio_sm.v : one PIO-style state machine, written for teaching.
//
// Implements the nine RP2040 PIO instructions (JMP WAIT IN OUT PUSH
// PULL MOV IRQ SET) with side-set, delay, wrap, autopush/autopull,
// 4-deep TX/RX FIFOs, EXEC, IRQ flags and an integer clock divider.
//
// Deliberate simplifications versus the real RP2040 (see the guide):
//   * integer clock divider only (no 8-bit fraction)
//   * autopull happens when an OUT needs data (no background refill)
//   * autopush is checked before the IN executes (stall if RX full)
//   * MOV STATUS compares TX FIFO level only; one SM, so IRQ "rel"
//     is accepted but has no effect
// =====================================================================
module mini_pio_sm (
    input  wire        clk,
    input  wire        rst,
    input  wire        en,
    // ---- instruction memory write port (host) ----
    input  wire        imem_we,
    input  wire [4:0]  imem_addr,
    input  wire [15:0] imem_wdata,
    // ---- forced instruction (host), like SMx_INSTR ----
    input  wire        force_exec,
    input  wire [15:0] force_instr,
    // ---- configuration (would be CSRs in a real chip) ----
    input  wire [15:0] clkdiv,          // >= 1
    input  wire [4:0]  wrap_bottom,
    input  wire [4:0]  wrap_top,
    input  wire [2:0]  sideset_count,   // includes the enable bit
    input  wire        side_en,         // MSB of side-set field = enable
    input  wire        side_pindir,     // side-set drives pindirs
    input  wire [4:0]  sideset_base,
    input  wire [4:0]  out_base,
    input  wire [5:0]  out_count,       // 0..32
    input  wire [4:0]  set_base,
    input  wire [2:0]  set_count,       // 0..5
    input  wire [4:0]  in_base,
    input  wire [4:0]  jmp_pin,
    input  wire        in_shift_right,
    input  wire        out_shift_right,
    input  wire        autopush,
    input  wire        autopull,
    input  wire [5:0]  push_thresh,     // 1..32
    input  wire [5:0]  pull_thresh,     // 1..32
    input  wire [2:0]  status_n,        // STATUS = (tx_level < status_n)
    // ---- FIFOs (host side) ----
    input  wire [31:0] tx_wdata,
    input  wire        tx_wvalid,
    output wire        tx_full,
    output wire [31:0] rx_rdata,
    output wire        rx_valid,        // RX FIFO not empty
    input  wire        rx_ren,
    // ---- pins ----
    input  wire [31:0] gpio_in,
    output reg  [31:0] pins_out,
    output reg  [31:0] pins_oe,
    // ---- interrupt flags ----
    output reg  [7:0]  irq_flags,
    input  wire [7:0]  irq_clear        // host write-1-to-clear
);
    // ----------------------------------------------------------------
    // Architectural state
    // ----------------------------------------------------------------
    reg [15:0] imem [0:31];
    reg [4:0]  pc;
    reg [31:0] x, y, isr, osr;
    reg [5:0]  isr_cnt, osr_cnt;        // shift counters, saturate at 32
    reg [4:0]  delay_cnt;
    reg        exec_pend;               // run exec_instr instead of imem[pc]
    reg [15:0] exec_instr;
    reg [15:0] div_cnt;

    // TX FIFO: host -> SM ; RX FIFO: SM -> host. 4 entries each.
    reg [31:0] txf [0:3]; reg [2:0] tx_lvl; reg [1:0] tx_rd, tx_wr;
    reg [31:0] rxf [0:3]; reg [2:0] rx_lvl; reg [1:0] rx_rd, rx_wr;
    assign tx_full  = (tx_lvl == 3'd4);
    assign rx_valid = (rx_lvl != 3'd0);
    assign rx_rdata = rxf[rx_rd];
    wire tx_empty = (tx_lvl == 3'd0);
    wire rx_full  = (rx_lvl == 3'd4);

    always @(posedge clk) if (imem_we) imem[imem_addr] <= imem_wdata;

    // ----------------------------------------------------------------
    // Helpers
    // ----------------------------------------------------------------
    function [31:0] rotr(input [31:0] v, input [4:0] s);
        rotr = (v >> s) | (v << (6'd32 - s));
    endfunction
    function [31:0] bitrev(input [31:0] v);
        integer k; begin for (k = 0; k < 32; k = k + 1) bitrev[k] = v[31-k]; end
    endfunction
    function [31:0] lomask(input [5:0] n);       // n ones, n = 0..32
        lomask = (n >= 32) ? 32'hFFFF_FFFF : ((32'd1 << n) - 1);
    endfunction

    // ----------------------------------------------------------------
    // Decode of the current instruction (combinational)
    // ----------------------------------------------------------------
    wire [15:0] ins    = exec_pend ? exec_instr : imem[pc];
    wire [2:0]  opc    = ins[15:13];
    wire [4:0]  dsf    = ins[12:8];              // delay / side-set field
    wire [2:0]  ss     = sideset_count;
    wire [4:0]  delay  = dsf & ((5'd1 << (3'd5 - ss)) - 1);
    wire [4:0]  ssraw  = dsf >> (3'd5 - ss);
    wire        ss_do  = (ss != 0) && (!side_en || ssraw[ss-1]);
    wire [2:0]  ss_n   = side_en ? ss - 1 : ss;  // number of side-set pins
    wire [4:0]  ss_val = ssraw & ((5'd1 << ss_n) - 1);
    wire [2:0]  f1     = ins[7:5];               // cond / src / dest
    wire [4:0]  f2     = ins[4:0];               // addr / bitcount / data
    wire [5:0]  nbits  = (f2 == 0) ? 6'd32 : {1'b0, f2};
    wire [31:0] pins_in = rotr(gpio_in, in_base);
    wire [5:0]  thr_push = push_thresh, thr_pull = pull_thresh;

    // ----------------------------------------------------------------
    // Main sequential process
    // ----------------------------------------------------------------
    reg        stall, jump, irq_wait_hold;
    reg [4:0]  jtarget;
    reg [31:0] data, src;
    reg [5:0]  k6;
    reg [2:0]  irqn;
    integer    i;
    reg        did_tx_pop, did_rx_push;
    reg [31:0] rx_push_val;

    always @(posedge clk) begin
        did_tx_pop = 1'b0; did_rx_push = 1'b0;

        if (rst) begin
            pc <= 0; x <= 0; y <= 0; isr <= 0; osr <= 0;
            isr_cnt <= 0; osr_cnt <= 6'd32;          // OSR starts "empty"
            delay_cnt <= 0; exec_pend <= 0; div_cnt <= 0;
            tx_lvl <= 0; tx_rd <= 0; tx_wr <= 0;
            rx_lvl <= 0; rx_rd <= 0; rx_wr <= 0;
            pins_out <= 0; pins_oe <= 0; irq_flags <= 0; irq_wait_hold <= 0;
        end else begin
            irq_flags <= irq_flags & ~irq_clear;
            if (force_exec) begin exec_pend <= 1'b1; exec_instr <= force_instr; end

            // ---------------- clock divider: one SM cycle per 'step' --
            if (en && div_cnt >= clkdiv - 1) begin
                div_cnt <= 0;
                if (delay_cnt != 0) begin
                    delay_cnt <= delay_cnt - 1'b1;         // idle in delay
                end else begin
                    stall = 1'b0; jump = 1'b0; jtarget = f2;

                    // side-set happens on the FIRST cycle of the instruction,
                    // even if the instruction then stalls
                    if (ss_do) for (i = 0; i < 5; i = i + 1)
                        if (i < ss_n) begin
                            if (side_pindir) pins_oe [(sideset_base + i) % 32] <= ss_val[i];
                            else             pins_out[(sideset_base + i) % 32] <= ss_val[i];
                        end

                    case (opc)
                    // ---------------------------------------------- JMP
                    3'b000: begin
                        case (f1)
                        3'd0: jump = 1'b1;
                        3'd1: jump = (x == 0);
                        3'd2: begin jump = (x != 0); x <= x - 1; end
                        3'd3: jump = (y == 0);
                        3'd4: begin jump = (y != 0); y <= y - 1; end
                        3'd5: jump = (x != y);
                        3'd6: jump = gpio_in[jmp_pin];
                        3'd7: jump = (osr_cnt < thr_pull);   // !OSRE
                        endcase
                    end
                    // ---------------------------------------------- WAIT
                    3'b001: begin
                        case (f1[1:0])
                        2'd0: stall = (gpio_in[f2] != f1[2]);
                        2'd1: stall = (pins_in[f2] != f1[2]);
                        2'd2: begin
                            stall = (irq_flags[f2[2:0]] != f1[2]);
                            if (!stall && f1[2]) irq_flags[f2[2:0]] <= 1'b0; // wait 1 clears
                        end
                        default: stall = 1'b0;
                        endcase
                    end
                    // ---------------------------------------------- IN
                    3'b010: begin
                        case (f1)
                        3'd0: src = pins_in;  3'd1: src = x;   3'd2: src = y;
                        3'd3: src = 0;        3'd6: src = isr; 3'd7: src = osr;
                        default: src = 0;
                        endcase
                        src = src & lomask(nbits);
                        k6  = (isr_cnt + nbits > 32) ? 6'd32 : isr_cnt + nbits;
                        if (autopush && k6 >= thr_push && rx_full) stall = 1'b1;
                        else begin
                            if (in_shift_right)
                                data = (nbits == 32) ? src : ((isr >> nbits) | (src << (6'd32 - nbits)));
                            else
                                data = (nbits == 32) ? src : ((isr << nbits) | src);
                            if (autopush && k6 >= thr_push) begin
                                did_rx_push = 1'b1; rx_push_val = data;
                                isr <= 0; isr_cnt <= 0;
                            end else begin
                                isr <= data; isr_cnt <= k6;
                            end
                        end
                    end
                    // ---------------------------------------------- OUT
                    3'b011: begin
                        src = osr; k6 = osr_cnt;
                        if (autopull && osr_cnt >= thr_pull) begin
                            if (tx_empty) stall = 1'b1;          // wait for data
                            else begin src = txf[tx_rd]; k6 = 0; did_tx_pop = 1'b1; end
                        end
                        if (!stall) begin
                            if (out_shift_right) begin
                                data = src & lomask(nbits);
                                src  = (nbits == 32) ? 32'd0 : src >> nbits;
                            end else begin
                                data = (nbits == 32) ? src : (src >> (6'd32 - nbits));
                                src  = (nbits == 32) ? 32'd0 : src << nbits;
                            end
                            osr <= src;
                            osr_cnt <= (k6 + nbits > 32) ? 6'd32 : k6 + nbits;
                            case (f1)
                            3'd0: for (i = 0; i < 32; i = i + 1)
                                      if (i < out_count) pins_out[(out_base + i) % 32] <= data[i];
                            3'd1: x <= data;
                            3'd2: y <= data;
                            3'd3: ;                                  // NULL
                            3'd4: for (i = 0; i < 32; i = i + 1)
                                      if (i < out_count) pins_oe[(out_base + i) % 32] <= data[i];
                            3'd5: begin jump = 1'b1; jtarget = data[4:0]; end
                            3'd6: begin isr <= data; isr_cnt <= nbits; end
                            3'd7: begin exec_instr <= data[15:0]; end
                            endcase
                        end
                    end
                    // ---------------------------------------------- PUSH / PULL
                    3'b100: begin
                        if (!ins[7]) begin                          // PUSH
                            if (ins[6] && isr_cnt < thr_push) ;     // iffull: no-op
                            else if (rx_full) stall = ins[5];       // block?
                            else begin did_rx_push = 1'b1; rx_push_val = isr; end
                            if (!stall && !(ins[6] && isr_cnt < thr_push)) begin
                                isr <= 0; isr_cnt <= 0;
                            end
                        end else begin                              // PULL
                            if (ins[6] && osr_cnt < thr_pull) ;     // ifempty: no-op
                            else if (tx_empty) begin
                                if (ins[5]) stall = 1'b1;           // block
                                else begin osr <= x; osr_cnt <= 0; end  // noblock: X
                            end else begin
                                osr <= txf[tx_rd]; osr_cnt <= 0; did_tx_pop = 1'b1;
                            end
                        end
                    end
                    // ---------------------------------------------- MOV
                    3'b101: begin
                        case (f2[2:0])
                        3'd0: src = pins_in; 3'd1: src = x;   3'd2: src = y;
                        3'd3: src = 0;
                        3'd5: src = (tx_lvl < status_n) ? 32'hFFFF_FFFF : 32'd0;
                        3'd6: src = isr;     3'd7: src = osr;
                        default: src = 0;
                        endcase
                        case (f2[4:3])
                        2'd1: src = ~src;
                        2'd2: src = bitrev(src);
                        default: ;
                        endcase
                        case (f1)
                        3'd0: for (i = 0; i < 32; i = i + 1)
                                  if (i < out_count) pins_out[(out_base + i) % 32] <= src[i];
                        3'd1: x <= src;
                        3'd2: y <= src;
                        3'd4: exec_instr <= src[15:0];
                        3'd5: begin jump = 1'b1; jtarget = src[4:0]; end
                        3'd6: begin isr <= src; isr_cnt <= 0; end
                        3'd7: begin osr <= src; osr_cnt <= 0; end
                        default: ;
                        endcase
                    end
                    // ---------------------------------------------- IRQ
                    3'b110: begin
                        irqn = f2[2:0];                     // 'rel' ignored: one SM
                        if (ins[6]) irq_flags[irqn] <= 1'b0;            // clear
                        else if (!irq_wait_hold) begin
                            irq_flags[irqn] <= 1'b1;                    // set
                            if (ins[5]) begin irq_wait_hold <= 1'b1; stall = 1'b1; end
                        end else begin                                  // waiting
                            if (irq_flags[irqn]) stall = 1'b1;
                            else irq_wait_hold <= 1'b0;
                        end
                    end
                    // ---------------------------------------------- SET
                    3'b111: begin
                        case (f1)
                        3'd0: for (i = 0; i < 5; i = i + 1)
                                  if (i < set_count) pins_out[(set_base + i) % 32] <= f2[i];
                        3'd1: x <= {27'd0, f2};
                        3'd2: y <= {27'd0, f2};
                        3'd4: for (i = 0; i < 5; i = i + 1)
                                  if (i < set_count) pins_oe[(set_base + i) % 32] <= f2[i];
                        default: ;
                        endcase
                    end
                    endcase

                    // ------------- program counter, delay, EXEC ---------
                    if (!stall) begin
                        // delay on OUT EXEC / MOV EXEC is ignored (as on RP2040)
                        delay_cnt <= ((opc == 3'b011 && f1 == 3'd7) ||
                                      (opc == 3'b101 && f1 == 3'd4)) ? 5'd0 : delay;
                        // OUT EXEC / MOV EXEC arm the next cycle
                        exec_pend <= (opc == 3'b011 && f1 == 3'd7) ||
                                     (opc == 3'b101 && f1 == 3'd4);
                        if (opc == 3'b011 && f1 == 3'd7) exec_instr <= data[15:0];
                        if (jump)              pc <= jtarget;
                        else if (exec_pend)    pc <= pc;          // EXEC'd: no advance
                        else if (pc == wrap_top) pc <= wrap_bottom;
                        else                   pc <= pc + 1'b1;
                    end
                end
            end else if (en) div_cnt <= div_cnt + 1'b1;

            // ---------------- FIFO bookkeeping (host + SM sides) -------
            if (tx_wvalid && !tx_full) begin txf[tx_wr] <= tx_wdata; tx_wr <= tx_wr + 1'b1; end
            if (did_tx_pop) tx_rd <= tx_rd + 1'b1;
            tx_lvl <= tx_lvl + (tx_wvalid && !tx_full) - did_tx_pop;

            if (did_rx_push) begin rxf[rx_wr] <= rx_push_val; rx_wr <= rx_wr + 1'b1; end
            if (rx_ren && rx_valid) rx_rd <= rx_rd + 1'b1;
            rx_lvl <= rx_lvl + did_rx_push - (rx_ren && rx_valid);
        end
    end
endmodule
