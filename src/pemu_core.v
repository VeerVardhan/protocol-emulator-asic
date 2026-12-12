/*
 * pemu_core.v -- four engines, shared instruction memory, register file,
 * GPIO combiner and IRQ flags, behind a simple parallel register bus.
 *
 * Copyright (c) 2026 VeerVardhan and team
 * SPDX-License-Identifier: Apache-2.0
 *
 * WHY A PARALLEL BUS
 *   The chip is reached through SPI (pemu_host_spi.v), but the core itself
 *   only sees "write register A with D" and "read register A". Keeping SPI
 *   out of the core lets the cocotb lockstep tests drive the core directly,
 *   one register access per clock, while separate tests cover the SPI link.
 *
 * REGISTER MAP: docs/registers.md (addresses are 8 bits, data 16 bits).
 */
`default_nettype none

module pemu_core (
    input  wire        clk,
    input  wire        rst,             // synchronous, active high
    // ---------------- register bus -----------------------------------------
    input  wire        bus_we,
    input  wire        bus_re,          // read strobe: pops the RX FIFO if addressed
    input  wire [7:0]  bus_addr,
    input  wire [15:0] bus_wdata,
    output reg  [15:0] bus_rdata,       // data of the register addressed in the previous clock
    // ---------------- GPIO pads (GPIO 0..18, see docs/registers.md) --------
    input  wire [18:0] gpio_pad_in,     // raw pad inputs
    output reg  [18:0] gpio_pad_out,
    output reg  [18:0] gpio_pad_oe,
    output wire        irq_out          // host interrupt
);
    localparam NE = 4;                   // number of engines

    // =====================================================================
    // Global registers
    // =====================================================================
    reg [3:0]  ctrl_en;
    reg [7:0]  irq_flags, irq_en;
    reg [37:0] owner;                    // 2 bits per GPIO, GPIO 0..18
    reg [7:0]  od;                       // open-drain enable, GPIO 0..7
    reg [18:0] sync_bypass;

    // Per-engine configuration registers, stored as arrays indexed by engine.
    reg [15:0] r_clkdiv_int [0:NE-1];
    reg [7:0]  r_clkdiv_frac[0:NE-1];
    reg [15:0] r_execctrl   [0:NE-1];
    reg [15:0] r_shiftctrl  [0:NE-1];
    reg [15:0] r_pinctrl    [0:NE-1];
    reg [13:0] r_pinctrl2   [0:NE-1];
    reg [5:0]  r_progbase   [0:NE-1];
    reg [15:0] r_toolcfg    [0:NE-1];
    reg [15:0] r_crc_poly   [0:NE-1];
    reg [15:0] r_crc_init   [0:NE-1];
    reg [15:0] r_match_val  [0:NE-1];
    reg [15:0] r_match_mask [0:NE-1];
    reg [1:0]  r_edgectrl   [0:NE-1];

    // ---------------- address decode -------------------------------------
    wire        sel_glob = (bus_addr[7:4] == 4'h0);          // 0x00..0x0F
    wire        sel_eng  = (bus_addr[7:6] == 2'b01);         // 0x40..0x7F
    wire        sel_imem = (bus_addr[7:6] == 2'b10);         // 0x80..0xBF
    wire [1:0]  eng_sel  = bus_addr[5:4];
    wire [3:0]  eng_reg  = bus_addr[3:0];

    // Strobes decoded from a CTRL write (they last exactly one clock).
    wire        ctrl_wr     = bus_we && sel_glob && bus_addr[3:0] == 4'h2;
    wire [3:0]  restart     = ctrl_wr ? bus_wdata[7:4]   : 4'd0;
    wire [3:0]  div_restart = ctrl_wr ? bus_wdata[11:8]  : 4'd0;
    wire [3:0]  flush       = ctrl_wr ? bus_wdata[15:12] : 4'd0;

    // =====================================================================
    // Instruction memory: 64 x 16 in two banks of 32 words.
    //   Bank 0 (imem 0x80-0x9F) serves engines 0 and 1, bank 1 (0xA0-0xBF)
    //   serves engines 2 and 3. Each engine's read port is a 32:1 mux over
    //   its own bank only, which halves the long fetch wires that made the
    //   shared 64-word version hard to route on 4 metal layers. The host can
    //   still read and write all 64 words.
    // =====================================================================
    reg  [15:0] imem [0:63];
    wire [5:0]  fetch_addr [0:NE-1];
    always @(posedge clk)
        if (bus_we && sel_imem) imem[bus_addr[5:0]] <= bus_wdata;

    // =====================================================================
    // GPIO input path: 2-flop synchroniser with per-pin bypass.
    // Output-only GPIOs (8..13) read back their own output value.
    // =====================================================================
    reg  [18:0] sync1, sync2;
    always @(posedge clk) begin
        sync1 <= gpio_pad_in;
        sync2 <= sync1;
    end
    wire [18:0] gpio_sync = (sync_bypass & sync1) | (~sync_bypass & sync2);
    wire [18:0] gpio_val  = {gpio_sync[18:14], gpio_pad_out[13:8], gpio_sync[7:0]};
    wire [31:0] gpio_all  = {13'd0, gpio_val};     // GPIO 19..31 read as 0

    // =====================================================================
    // Engines
    // =====================================================================
    wire [7:0]  e_out [0:NE-1];
    wire [7:0]  e_oe  [0:NE-1];
    wire [7:0]  e_irq_set [0:NE-1];
    wire [7:0]  e_irq_clr [0:NE-1];
    wire [15:0] e_rx_rdata[0:NE-1];
    wire [2:0]  e_tx_lvl [0:NE-1];
    wire [2:0]  e_rx_lvl [0:NE-1];
    wire [4:0]  e_pc  [0:NE-1];
    wire [7:0]  e_tstat [0:NE-1];
    wire [4:0]  e_winbase [0:NE-1];

    genvar g;
    generate for (g = 0; g < NE; g = g + 1) begin : eng
        // Window inputs: GPIO[(WINBASE + i) mod 32], i = 0..7.
        wire [4:0] wb = r_pinctrl2[g][13:9];
        wire [7:0] win;
        genvar w;
        for (w = 0; w < 8; w = w + 1) begin : win_g
            wire [4:0] gi = wb + w[4:0];
            assign win[w] = gpio_all[gi];
        end
        assign e_winbase[g] = wb;

        // Host-side strobes for this engine.
        wire hit      = sel_eng && (eng_sel == g);
        wire tx_push  = bus_we && hit && eng_reg == 4'h0;
        wire rx_pop   = bus_re && hit && eng_reg == 4'h0;
        wire force_v  = bus_we && hit && eng_reg == 4'h8;

        pemu_engine #(.ENGINE_ID(g)) u_engine (
            .clk(clk), .rst(rst),
            .en(ctrl_en[g]), .restart(restart[g]), .div_restart(div_restart[g]), .flush(flush[g]),
            .clkdiv_int(r_clkdiv_int[g]), .clkdiv_frac(r_clkdiv_frac[g]),
            .wrap_bottom(r_execctrl[g][4:0]), .wrap_top(r_execctrl[g][9:5]),
            .side_en(r_execctrl[g][10]), .side_pindir(r_execctrl[g][11]),
            .jmp_sel(r_execctrl[g][14:12]), .status_sel(r_execctrl[g][15]),
            .autopush(r_shiftctrl[g][0]), .autopull(r_shiftctrl[g][1]),
            .in_shiftdir(r_shiftctrl[g][2]), .out_shiftdir(r_shiftctrl[g][3]),
            .push_thresh(r_shiftctrl[g][7:4]), .pull_thresh(r_shiftctrl[g][11:8]),
            .status_n(r_shiftctrl[g][14:12]),
            .out_base(r_pinctrl[g][2:0]), .out_count(r_pinctrl[g][6:3]),
            .set_base(r_pinctrl[g][9:7]), .set_count(r_pinctrl[g][12:10]),
            .sideset_base(r_pinctrl[g][15:13]),
            .sideset_count(r_pinctrl2[g][2:0]), .in_base(r_pinctrl2[g][5:3]),
            .jmp_pin(r_pinctrl2[g][8:6]),
            .progbase(r_progbase[g]),
            .crc_len_m1(r_toolcfg[g][3:0]), .crc_align(r_toolcfg[g][4]),
            .line_mode(r_toolcfg[g][6:5]), .stuff_limit(r_toolcfg[g][9:7]),
            .stuff_mode(r_toolcfg[g][10]), .stuff_pol(r_toolcfg[g][11]),
            .edge_pin(r_toolcfg[g][14:12]), .edge_period(r_toolcfg[g][15]),
            .edge_mode(r_edgectrl[g]),
            .crc_poly(r_crc_poly[g]), .crc_init(r_crc_init[g]),
            .match_val(r_match_val[g]), .match_mask(r_match_mask[g]),
            .fetch_addr(fetch_addr[g]), .imem_rdata(imem[(g / 2) * 32 + fetch_addr[g][4:0]]),  // bank = engine / 2
            .force_valid(force_v), .force_instr(bus_wdata),
            .tx_push(tx_push), .tx_wdata(bus_wdata),
            .rx_pop(rx_pop), .rx_rdata(e_rx_rdata[g]),
            .tx_level(e_tx_lvl[g]), .rx_level(e_rx_lvl[g]),
            .win_in(win), .gpio_in(gpio_all),
            .pins_out(e_out[g]), .pins_oe(e_oe[g]),
            .irq_flags(irq_flags), .irq_set(e_irq_set[g]), .irq_clr(e_irq_clr[g]),
            .pc_out(e_pc[g]), .tstat(e_tstat[g])
        );
    end endgenerate

    // =====================================================================
    // GPIO output combiner: each GPIO follows its owner engine, if the GPIO
    // lies inside that engine's window; open-drain GPIOs only pull low.
    // =====================================================================
    integer p;
    wire [18:0] od_all = {11'd0, od};     // only GPIO 0..7 can be open-drain
    reg [1:0] own;
    reg [4:0] off;
    reg       o, oe;
    always @* begin
        for (p = 0; p < 19; p = p + 1) begin
            own = owner[2*p +: 2];
            off = p[4:0] - e_winbase[own];             // offset inside the window
            o   = (off < 5'd8) ? e_out[own][off[2:0]] : 1'b0;
            oe  = (off < 5'd8) ? e_oe [own][off[2:0]] : 1'b0;
            if (od_all[p]) begin
                gpio_pad_out[p] = 1'b0;
                gpio_pad_oe[p]  = oe & ~o;
            end else begin
                gpio_pad_out[p] = o;
                gpio_pad_oe[p]  = oe;
            end
        end
    end

    // =====================================================================
    // IRQ flags: new = (old & ~clears) | sets, from all engines and the host.
    // =====================================================================
    wire        irq_wr   = bus_we && sel_glob && bus_addr[3:0] == 4'h4;
    wire [7:0]  host_clr = irq_wr ? bus_wdata[7:0]  : 8'd0;
    wire [7:0]  host_set = irq_wr ? bus_wdata[15:8] : 8'd0;
    wire [7:0]  all_clr  = e_irq_clr[0] | e_irq_clr[1] | e_irq_clr[2] | e_irq_clr[3] | host_clr;
    wire [7:0]  all_set  = e_irq_set[0] | e_irq_set[1] | e_irq_set[2] | e_irq_set[3] | host_set;
    assign irq_out = |(irq_flags & irq_en);

    // =====================================================================
    // Register writes
    // =====================================================================
    integer e;
    always @(posedge clk) begin
        if (rst) begin
            ctrl_en <= 4'd0; irq_flags <= 8'd0; irq_en <= 8'd0;
            owner <= 38'd0; od <= 8'd0; sync_bypass <= 19'd0;
            for (e = 0; e < NE; e = e + 1) begin
                r_clkdiv_int[e] <= 16'd1;  r_clkdiv_frac[e] <= 8'd0;
                r_execctrl[e]   <= 16'h03E0;           // WRAP_TOP = 31
                r_shiftctrl[e]  <= 16'h000C;           // both directions right, like PIO
                r_pinctrl[e]    <= 16'd0; r_pinctrl2[e] <= 14'd0;
                r_progbase[e]   <= 6'd0;  r_toolcfg[e]  <= 16'd0;
                r_crc_poly[e]   <= 16'd0; r_crc_init[e] <= 16'd0;
                r_match_val[e]  <= 16'd0; r_match_mask[e] <= 16'd0;
                r_edgectrl[e]   <= 2'd0;
            end
        end else begin
            irq_flags <= (irq_flags & ~all_clr) | all_set;
            if (bus_we && sel_glob) begin
                case (bus_addr[3:0])
                4'h2: ctrl_en <= bus_wdata[3:0];
                4'h5: irq_en  <= bus_wdata[7:0];
                4'h6: owner[15:0]  <= bus_wdata;
                4'h7: owner[31:16] <= bus_wdata;
                4'h8: owner[37:32] <= bus_wdata[5:0];
                4'h9: od <= bus_wdata[7:0];
                4'hA: sync_bypass[15:0]  <= bus_wdata;
                4'hB: sync_bypass[18:16] <= bus_wdata[2:0];
                default: ;
                endcase
            end
            if (bus_we && sel_eng) begin
                case (eng_reg)
                4'h1: r_clkdiv_int [eng_sel] <= bus_wdata;
                4'h2: r_clkdiv_frac[eng_sel] <= bus_wdata[7:0];
                4'h3: r_execctrl   [eng_sel] <= bus_wdata;
                4'h4: r_shiftctrl  [eng_sel] <= bus_wdata;
                4'h5: r_pinctrl    [eng_sel] <= bus_wdata;
                4'h6: r_pinctrl2   [eng_sel] <= bus_wdata[13:0];
                4'h7: r_progbase   [eng_sel] <= bus_wdata[5:0];
                4'h9: r_toolcfg    [eng_sel] <= bus_wdata;
                4'hA: r_crc_poly   [eng_sel] <= bus_wdata;
                4'hB: r_crc_init   [eng_sel] <= bus_wdata;
                4'hC: r_match_val  [eng_sel] <= bus_wdata;
                4'hD: r_match_mask [eng_sel] <= bus_wdata;
                4'hE: r_edgectrl   [eng_sel] <= bus_wdata[1:0];
                default: ;
                endcase
            end
        end
    end

    // =====================================================================
    // Register reads (combinational on bus_addr)
    // =====================================================================
    wire [3:0] tx_full_v  = {e_tx_lvl[3] == 3'd4, e_tx_lvl[2] == 3'd4, e_tx_lvl[1] == 3'd4, e_tx_lvl[0] == 3'd4};
    wire [3:0] tx_empty_v = {e_tx_lvl[3] == 3'd0, e_tx_lvl[2] == 3'd0, e_tx_lvl[1] == 3'd0, e_tx_lvl[0] == 3'd0};
    wire [3:0] rx_full_v  = {e_rx_lvl[3] == 3'd4, e_rx_lvl[2] == 3'd4, e_rx_lvl[1] == 3'd4, e_rx_lvl[0] == 3'd4};
    wire [3:0] rx_empty_v = {e_rx_lvl[3] == 3'd0, e_rx_lvl[2] == 3'd0, e_rx_lvl[1] == 3'd0, e_rx_lvl[0] == 3'd0};

    // The read mux is split into two clocked stages so that it is not the
    // critical path: stage 1 registers one candidate per address region
    // (global, engine, instruction memory) selected by the low address bits;
    // stage 2 picks the region with the registered address. bus_rdata is
    // therefore the value of the register addressed one clock earlier. The
    // SPI link only captures read data two clocks after setting the address,
    // so this costs nothing. A FIFO read pops in the clock bus_re is high and
    // returns the head as it was in the previous clock.
    reg [15:0] rd_glob, rd_eng, rd_imem;
    reg [1:0]  rd_region;                 // registered bus_addr[7:6]
    always @(posedge clk) begin
        rd_region <= bus_addr[7:6];
        case (bus_addr[3:0])
        4'h0: rd_glob <= (bus_addr[5:4] == 2'b00) ? 16'h5045 : 16'd0;
        4'h1: rd_glob <= (bus_addr[5:4] == 2'b00) ? 16'h0100 : 16'd0;
        4'h2: rd_glob <= {12'd0, ctrl_en};
        4'h3: rd_glob <= {rx_empty_v, rx_full_v, tx_empty_v, tx_full_v};
        4'h4: rd_glob <= {8'd0, irq_flags};
        4'h5: rd_glob <= {8'd0, irq_en};
        4'h6: rd_glob <= owner[15:0];
        4'h7: rd_glob <= owner[31:16];
        4'h8: rd_glob <= {10'd0, owner[37:32]};
        4'h9: rd_glob <= {8'd0, od};
        4'hA: rd_glob <= sync_bypass[15:0];
        4'hB: rd_glob <= {13'd0, sync_bypass[18:16]};
        4'hC: rd_glob <= gpio_val[15:0];
        4'hD: rd_glob <= {13'd0, gpio_val[18:16]};
        default: rd_glob <= 16'd0;
        endcase
        if (bus_addr[5:4] != 2'b00) rd_glob <= 16'd0;       // 0x10..0x3F are unused
        case (eng_reg)
        4'h0: rd_eng <= e_rx_rdata[eng_sel];
        4'h1: rd_eng <= r_clkdiv_int[eng_sel];
        4'h2: rd_eng <= {8'd0, r_clkdiv_frac[eng_sel]};
        4'h3: rd_eng <= r_execctrl[eng_sel];
        4'h4: rd_eng <= r_shiftctrl[eng_sel];
        4'h5: rd_eng <= r_pinctrl[eng_sel];
        4'h6: rd_eng <= {2'd0, r_pinctrl2[eng_sel]};
        4'h7: rd_eng <= {10'd0, r_progbase[eng_sel]};
        4'h8: rd_eng <= {11'd0, e_pc[eng_sel]};
        4'h9: rd_eng <= r_toolcfg[eng_sel];
        4'hA: rd_eng <= r_crc_poly[eng_sel];
        4'hB: rd_eng <= r_crc_init[eng_sel];
        4'hC: rd_eng <= r_match_val[eng_sel];
        4'hD: rd_eng <= r_match_mask[eng_sel];
        4'hE: rd_eng <= {14'd0, r_edgectrl[eng_sel]};
        4'hF: rd_eng <= {e_tstat[eng_sel][7:5], e_tstat[eng_sel][4:0],
                         1'b0, e_rx_lvl[eng_sel], 1'b0, e_tx_lvl[eng_sel]};
        endcase
        rd_imem <= imem[bus_addr[5:0]];
    end

    always @* begin
        case (rd_region)
        2'b00:   bus_rdata = rd_glob;
        2'b01:   bus_rdata = rd_eng;
        2'b10:   bus_rdata = rd_imem;
        default: bus_rdata = 16'd0;
        endcase
    end

endmodule
`default_nettype wire
