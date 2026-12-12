/*
 * project.v -- Tiny Tapeout top level of PEMU, the programmable protocol
 * emulator (docs/isa.md, docs/registers.md).
 *
 * Copyright (c) 2026 VeerVardhan and team
 * SPDX-License-Identifier: Apache-2.0
 *
 * This file only maps pads: the host SPI link goes to pemu_host_spi, and
 * the 19 protocol pins form GPIO 0..18 of pemu_core:
 *   GPIO 0..7   = uio[0..7]     (bidirectional, optional open-drain)
 *   GPIO 8..13  = uo_out[2..7]  (output only)
 *   GPIO 14..18 = ui_in[3..7]   (input only)
 */
`default_nettype none

module tt_um_veervardhan_pemu (
    input  wire [7:0] ui_in,    // [0] SCK, [1] CS_n, [2] MOSI, [7:3] GPIO 14..18
    output wire [7:0] uo_out,   // [0] MISO, [1] IRQ, [7:2] GPIO 8..13
    input  wire [7:0] uio_in,   // GPIO 0..7 inputs
    output wire [7:0] uio_out,  // GPIO 0..7 outputs
    output wire [7:0] uio_oe,   // GPIO 0..7 output enables (1 = drive)
    input  wire       ena,      // always 1 when powered; unused
    input  wire       clk,
    input  wire       rst_n
);
    // Synchronous active-high reset used everywhere inside the design.
    wire rst = !rst_n;

    // ---------------- host SPI link -> register bus ---------------------------
    wire        bus_we, bus_re, miso;
    wire [7:0]  bus_addr;
    wire [15:0] bus_wdata, bus_rdata;

    pemu_host_spi u_spi (
        .clk(clk), .rst(rst),
        .sck(ui_in[0]), .csn(ui_in[1]), .mosi(ui_in[2]), .miso(miso),
        .bus_we(bus_we), .bus_re(bus_re), .bus_addr(bus_addr),
        .bus_wdata(bus_wdata), .bus_rdata(bus_rdata)
    );

    // ---------------- the protocol engines ------------------------------------
    wire [18:0] pad_out, pad_oe;
    wire        irq;

    pemu_core u_core (
        .clk(clk), .rst(rst),
        .bus_we(bus_we), .bus_re(bus_re), .bus_addr(bus_addr),
        .bus_wdata(bus_wdata), .bus_rdata(bus_rdata),
        .gpio_pad_in({ui_in[7:3], 6'd0, uio_in}),
        .gpio_pad_out(pad_out), .gpio_pad_oe(pad_oe),
        .irq_out(irq)
    );

    assign uo_out  = {pad_out[13:8], irq, miso};
    assign uio_out = pad_out[7:0];
    assign uio_oe  = pad_oe[7:0];

    // Pads that have no use in this design.
    wire _unused = &{ena, pad_oe[18:8], pad_out[18:14], 1'b0};

endmodule
`default_nettype wire
