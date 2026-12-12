/*
 * pemu_host_spi.v -- SPI target that turns host transactions into register
 * bus accesses for pemu_core (protocol: docs/registers.md section 2).
 *
 * Copyright (c) 2026 VeerVardhan and team
 * SPDX-License-Identifier: Apache-2.0
 *
 * WHY OVERSAMPLING
 *   SCK, CS_n and MOSI are sampled by the chip clock through 2-flop
 *   synchronisers and SCK edges are detected in the clk domain. The whole
 *   chip therefore has a single clock domain, which removes clock-domain
 *   crossing bugs at the price of a lower SPI speed (SCK <= clk / 8).
 *
 * FRAME
 *   bit 0..7   command: [7] write, [6] fixed address
 *   bit 8..15  address
 *   then 16-bit words, MSB first. The bus access for a word is issued one
 *   clock after its last bit is sampled (registered strobes).
 */
`default_nettype none

module pemu_host_spi (
    input  wire        clk,
    input  wire        rst,
    // ---------------- SPI pins --------------------------------------------
    input  wire        sck,
    input  wire        csn,
    input  wire        mosi,
    output reg         miso,
    // ---------------- register bus to the core ------------------------------
    output reg         bus_we,
    output reg         bus_re,
    output reg  [7:0]  bus_addr,
    output reg  [15:0] bus_wdata,
    input  wire [15:0] bus_rdata
);
    // ---------------- synchronisers and edge detection ----------------------
    reg [2:0] sck_s;                 // [2] is the previous value of [1]
    reg [1:0] csn_s, mosi_s;
    always @(posedge clk) begin
        sck_s  <= {sck_s[1:0], sck};
        csn_s  <= {csn_s[0], csn};
        mosi_s <= {mosi_s[0], mosi};
    end
    wire active = !csn_s[1];
    wire rise   = active && (sck_s[2:1] == 2'b01);
    wire fall   = active && (sck_s[2:1] == 2'b10);

    // ---------------- frame state ---------------------------------------------
    reg [5:0]  bitcnt;               // bits received in this frame (16..31 in data)
    reg [15:0] sh_in;                // incoming bits
    reg        is_write, fixed_addr;
    reg [15:0] sh_out;               // outgoing read data
    reg        want_read, want_write; // registered requests for the next clock

    always @(posedge clk) begin
        bus_we <= 1'b0;
        bus_re <= 1'b0;
        if (rst) begin
            bitcnt <= 6'd0; sh_in <= 16'd0; sh_out <= 16'd0; miso <= 1'b0;
            is_write <= 1'b0; fixed_addr <= 1'b0; bus_addr <= 8'd0; bus_wdata <= 16'd0;
            want_read <= 1'b0; want_write <= 1'b0;
        end else if (!active) begin
            // Between frames: forget the partial frame.
            bitcnt <= 6'd0; sh_out <= 16'd0; miso <= 1'b0;
            want_read <= 1'b0; want_write <= 1'b0;
        end else begin
            // ---- issue the bus access requested on the previous clock ----
            if (want_write) begin
                bus_we <= 1'b1; want_write <= 1'b0;
            end
            if (want_read) begin
                bus_re <= 1'b1; want_read <= 1'b0;
            end
            // Read data is captured in the clock where bus_re is high.
            if (bus_re) sh_out <= bus_rdata;
            // After a bus access, step the address for the next word.
            if ((bus_we || bus_re) && !fixed_addr) bus_addr <= bus_addr + 8'd1;

            // ---- sample MOSI on rising SCK ------------------------------------
            if (rise) begin
                sh_in  <= {sh_in[14:0], mosi_s[1]};
                bitcnt <= (bitcnt == 6'd31) ? 6'd16 : bitcnt + 6'd1;
                if (bitcnt == 6'd7) begin                    // command byte complete
                    is_write   <= sh_in[6];
                    fixed_addr <= sh_in[5];
                end
                if (bitcnt == 6'd15) begin                   // address byte complete
                    bus_addr   <= {sh_in[6:0], mosi_s[1]};
                    if (!is_write) want_read <= 1'b1;        // fetch the first word
                end
                if (bitcnt == 6'd31) begin                   // a data word complete
                    if (is_write) begin
                        bus_wdata  <= {sh_in[14:0], mosi_s[1]};
                        want_write <= 1'b1;
                    end else begin
                        want_read <= 1'b1;                   // fetch the next word
                    end
                end
            end
            // ---- drive MISO on falling SCK --------------------------------------
            if (fall) begin
                miso   <= sh_out[15];
                sh_out <= {sh_out[14:0], 1'b0};
            end
        end
    end
endmodule
`default_nettype wire
