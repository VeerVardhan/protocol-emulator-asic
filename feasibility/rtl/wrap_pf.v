module wrap_pf (input clk, input rst, input we, input [5:0] waddr, input [15:0] wdata,
  input [15:0] tx_wdata, input tx_wvalid, input rx_ren, input [7:0] gpio_in, input [127:0] cfg,
  output [7:0] po, output [7:0] poe, output [15:0] rx_rdata, output rx_valid, output tx_full, output [7:0] irq);
  wire [5:0] pc; wire [15:0] ins;
  imem_latch #(.D(64), .NE(1)) m (.clk(clk), .we(we), .waddr(waddr), .wdata(wdata), .raddr(pc), .rdata(ins));
  engine_pf #(.W(16), .NP(8), .FD(4), .AW(6)) e (.clk(clk), .rst(rst), .en(1'b1), .fetch_addr(pc), .imem_rdata(ins),
   .force_exec(1'b0), .force_instr(16'd0), .clkdiv(cfg[23:0]), .wrap_bottom(cfg[29:24]), .wrap_top(cfg[35:30]),
   .sideset_count(cfg[38:36]), .side_en(cfg[39]), .side_pindir(cfg[40]), .sideset_base(cfg[45:41]), .out_base(cfg[50:46]),
   .out_count(cfg[56:51]), .set_base(cfg[61:57]), .set_count(cfg[64:62]), .in_base(cfg[69:65]), .jmp_pin(cfg[74:70]),
   .in_shift_right(cfg[75]), .out_shift_right(cfg[76]), .autopush(cfg[77]), .autopull(cfg[78]), .push_thresh(cfg[84:79]),
   .pull_thresh(cfg[90:85]), .status_n(cfg[93:91]), .tx_wdata(tx_wdata), .tx_wvalid(tx_wvalid), .tx_full(tx_full),
   .rx_rdata(rx_rdata), .rx_valid(rx_valid), .rx_ren(rx_ren), .gpio_in(gpio_in), .pins_out(po), .pins_oe(poe),
   .irq_flags(irq), .irq_clear(cfg[101:94]));
endmodule
