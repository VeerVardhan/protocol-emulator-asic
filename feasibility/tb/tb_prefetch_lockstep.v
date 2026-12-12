`timescale 1ns/1ps
// Lockstep: engine (fetch in same cycle) vs engine_pf (prefetch). Random programs
// without PC-redirect/EXEC instructions must give identical pin/reg/FIFO traces.
module tb;
  parameter W=16, NP=8, AW=6;
  reg clk=0, rst=1, en=0; always #5 clk=~clk;
  reg [15:0] mem [0:63];
  wire [AW-1:0] pcA, faB;
  reg [W-1:0] txd; reg txv, rxr; reg [NP-1:0] gin; reg [7:0] iclr;
  reg [23:0] clkdiv; reg [5:0] wb, wt; reg [2:0] ssc; reg sse, ssp; reg [4:0] ssb, ob, sb, ib, jp;
  reg [5:0] oc, pt, lt; reg [2:0] sc, sn; reg isr_r, osr_r, ap, al;
  wire [NP-1:0] poA, oeA, poB, oeB; wire [W-1:0] rdA, rdB; wire rvA, rvB, tfA, tfB; wire [7:0] irqA, irqB;
`define CONN .clk(clk),.rst(rst),.en(en),.force_exec(1'b0),.force_instr(16'd0),.clkdiv(clkdiv),.wrap_bottom(wb),.wrap_top(wt),\
 .sideset_count(ssc),.side_en(sse),.side_pindir(ssp),.sideset_base(ssb),.out_base(ob),.out_count(oc),.set_base(sb),.set_count(sc),\
 .in_base(ib),.jmp_pin(jp),.in_shift_right(isr_r),.out_shift_right(osr_r),.autopush(ap),.autopull(al),.push_thresh(pt),.pull_thresh(lt),\
 .status_n(sn),.tx_wdata(txd),.tx_wvalid(txv),.rx_ren(rxr),.gpio_in(gin),.irq_clear(iclr)
  engine    #(.W(W),.NP(NP),.FD(4),.AW(AW)) A (`CONN, .pc(pcA), .imem_rdata(mem[pcA]), .tx_full(tfA), .rx_rdata(rdA), .rx_valid(rvA), .pins_out(poA), .pins_oe(oeA), .irq_flags(irqA));
  engine_pf #(.W(W),.NP(NP),.FD(4),.AW(AW)) B (`CONN, .fetch_addr(faB), .imem_rdata(mem[faB]), .tx_full(tfB), .rx_rdata(rdB), .rx_valid(rvB), .pins_out(poB), .pins_oe(oeB), .irq_flags(irqB));
  integer seed, i, cyc, run, errs=0, checked=0, execd=0;
  reg [15:0] ins; reg [AW-1:0] lastpc;
  function [15:0] rnd_ins(input integer dummy); reg [15:0] r; begin
    r = $random(seed);
    while ((r[15:13]==3'b011 && (r[7:5]==3'd5 || r[7:5]==3'd7)) || (r[15:13]==3'b101 && (r[7:5]==3'd5 || r[7:5]==3'd4)))
      r = $random(seed);
    // bias JMP targets into the program
    if (r[15:13]==3'b000) r[4:0] = r[4:0] % 24;
    if ($random(seed) & 3) r[12:8] = 5'd0;
    rnd_ins = r; end endfunction
  initial begin
    seed = 1;
    if (!$value$plusargs("seed=%d", seed)) seed = 1;
    for (run=0; run<200; run=run+1) begin
      for (i=0;i<64;i=i+1) mem[i] = rnd_ins(0);
      clkdiv = 0; clkdiv[23:8] = (($random(seed) & 3)==0) ? 2 : 1;
      wb = 0; wt = 6'd8 + ($random(seed) % 16 + 16) % 16;
      ssc = $random(seed) % 3; if (ssc>2) ssc=0; sse = 0; ssp = $random(seed); ssb = $random(seed) & 7;
      ob = $random(seed) & 7; oc = 1 + ($random(seed) & 7); sb = $random(seed) & 7; sc = $random(seed) % 6; if (sc>5) sc=5;
      ib = $random(seed) & 7; jp = $random(seed) & 7; isr_r=$random(seed); osr_r=$random(seed); ap=$random(seed); al=$random(seed);
      pt = 1 + ($random(seed) & 15); lt = 1 + ($random(seed) & 15); sn = $random(seed);
      txv=0; rxr=0; gin=0; iclr=0; txd=0;
      rst=1; en=0; repeat(3) @(posedge clk); #1 rst=0; repeat(2) @(posedge clk); #1 en=1;
      for (cyc=0; cyc<400; cyc=cyc+1) begin
        @(negedge clk);
        if ({poA,oeA,rdA,rvA,tfA,irqA,A.x,A.y,A.isr,A.osr} !== {poB,oeB,rdB,rvB,tfB,irqB,B.x,B.y,B.isr,B.osr}) begin
          errs=errs+1;
          if (errs<5) $display("MISMATCH run %0d cyc %0d pcA=%0d pcB=%0d poA=%h poB=%h xA=%h xB=%h", run, cyc, pcA, B.pc, poA, poB, A.x, B.x);
        end
        checked=checked+1;
        if (pcA != lastpc) execd=execd+1; lastpc = pcA;
        gin = $random(seed); txv = $random(seed); txd = $random(seed); rxr = $random(seed); iclr = (($random(seed) & 7)==0) ? $random(seed) : 0;
      end
    end
    $display("DONE runs=200 cycles_checked=%0d mismatches=%0d pc_changes=%0d", checked, errs, execd);
    $finish;
  end
endmodule
