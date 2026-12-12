// Small differentiator blocks for area/timing estimates (not verified designs).
module crc_unit #(parameter N=32) (input clk, input rst, input load, input [N-1:0] init,
  input [N-1:0] poly, input [5:0] len, input bit_valid, input bit_in, output reg [N-1:0] crc);
  // serial Galois LFSR, configurable polynomial and length (1..N), MSB at bit len-1
  wire top = crc[len-1] ^ bit_in;
  wire [N-1:0] msk = (len >= N) ? {N{1'b1}} : (({{(N-1){1'b0}},1'b1} << len) - 1);
  always @(posedge clk) if (rst) crc <= 0; else if (load) crc <= init;
    else if (bit_valid) crc <= ((crc << 1) ^ (top ? poly : {N{1'b0}})) & msk;
endmodule

module crc_unit8 #(parameter N=32) (input clk, input rst, input load, input [N-1:0] init,
  input [N-1:0] poly, input [5:0] len, input byte_valid, input [7:0] byte_in, output reg [N-1:0] crc);
  // 8 bits per cycle variant (unrolled)
  integer i; reg [N-1:0] c; reg t;
  wire [N-1:0] msk = (len >= N) ? {N{1'b1}} : (({{(N-1){1'b0}},1'b1} << len) - 1);
  always @(posedge clk) if (rst) crc <= 0; else if (load) crc <= init;
    else if (byte_valid) begin c = crc;
      for (i=7;i>=0;i=i-1) begin t = c[len-1]^byte_in[i]; c = ((c<<1) ^ (t?poly:{N{1'b0}})) & msk; end
      crc <= c; end
endmodule

module bitstuff (input clk, input rst, input [3:0] limit, input mode_equal, input stuff_pol,
  input bit_valid, input bit_in, output stuff_now, output reg [3:0] run, output reg last);
  // counts run of equal bits (CAN) or of 'stuff_pol' bits (USB); flags insert/remove slot
  wire same = mode_equal ? (bit_in == last) : (bit_in == stuff_pol);
  assign stuff_now = (run == limit);
  always @(posedge clk) if (rst) begin run <= 0; last <= 0; end
    else if (bit_valid) begin
      if (stuff_now) begin run <= mode_equal ? 4'd1 : 4'd0; last <= bit_in; end
      else begin run <= same ? run + 1'b1 : (mode_equal ? 4'd1 : 4'd0); last <= bit_in; end
    end
endmodule

module linecode (input clk, input rst, input [1:0] mode, input bit_valid, input bit_in,
  input line_in, input sample, output reg line_out, output reg dec_bit);
  // mode 0 plain, 1 NRZI (0 = toggle, USB), 2 Manchester (2 half-bits, phase), 3 NRZI-1
  reg prev_tx, prev_rx, half;
  always @(posedge clk) if (rst) begin line_out<=0; prev_tx<=0; prev_rx<=0; half<=0; dec_bit<=0; end
    else begin
      if (bit_valid) case (mode)
        2'd0: line_out <= bit_in;
        2'd1: line_out <= bit_in ? line_out : ~line_out;
        2'd2: begin line_out <= half ? prev_tx : ~bit_in; prev_tx <= bit_in; half <= ~half; end
        2'd3: line_out <= bit_in ? ~line_out : line_out;
      endcase
      if (sample) begin
        dec_bit <= (mode==2'd1) ? (line_in == prev_rx) : (mode==2'd3) ? (line_in != prev_rx) : line_in;
        prev_rx <= line_in;
      end
    end
endmodule

module edge_capture #(parameter CW=16, parameter NP=16) (input clk, input rst, input [NP-1:0] pins,
  input [3:0] sel, input [1:0] edge_mode, input rd, output reg [CW-1:0] stamp, output reg valid,
  output reg [CW-1:0] free);
  reg p; wire cur = pins[sel];
  wire hit = (edge_mode==2'd1 & cur & ~p) | (edge_mode==2'd2 & ~cur & p) | (edge_mode==2'd3 & (cur^p));
  always @(posedge clk) if (rst) begin p<=0; free<=0; stamp<=0; valid<=0; end
    else begin p <= cur; free <= free + 1'b1;
      if (hit) begin stamp <= free; valid <= 1'b1; end else if (rd) valid <= 1'b0; end
endmodule

module match_unit #(parameter W=16) (input clk, input rst, input we, input [W-1:0] val_in,
  input [W-1:0] mask_in, input [W-1:0] isr, output match);
  reg [W-1:0] val, mask;
  always @(posedge clk) if (rst) begin val<=0; mask<=0; end else if (we) begin val<=val_in; mask<=mask_in; end
  assign match = ((isr ^ val) & mask) == 0;
endmodule

// Output combiner: 4 engines x NP pins -> NP pads, priority by engine index,
// per-pin open-drain mode, 2-flop input synchronisers with bypass.
module pinmux #(parameter NE=4, parameter NP=16) (input clk, input rst,
  input [NE*NP-1:0] e_out, input [NE*NP-1:0] e_oe, input [NE*NP-1:0] e_own,
  input [NP-1:0] od_mode, input [NP-1:0] sync_bypass,
  input [NP-1:0] pad_in, output reg [NP-1:0] pad_out, output reg [NP-1:0] pad_oe, output [NP-1:0] pins_in);
  integer e, p; reg [NP-1:0] o, oe;
  always @* begin o = 0; oe = 0;
    for (p=0;p<NP;p=p+1) for (e=NE-1;e>=0;e=e-1) if (e_own[e*NP+p]) begin o[p]=e_out[e*NP+p]; oe[p]=e_oe[e*NP+p]; end
    for (p=0;p<NP;p=p+1) if (od_mode[p]) begin oe[p] = oe[p] & ~o[p]; o[p] = 1'b0; end
  end
  always @(posedge clk) if (rst) begin pad_out<=0; pad_oe<=0; end else begin pad_out<=o; pad_oe<=oe; end
  reg [NP-1:0] s1, s2;
  always @(posedge clk) begin s1 <= pad_in; s2 <= s1; end
  assign pins_in = (sync_bypass & s1) | (~sync_bypass & s2);
endmodule

// Shared instruction memory in flops, 1 write port, NE read ports
module imem_flops #(parameter D=64, parameter NE=4) (input clk, input we, input [$clog2(D)-1:0] waddr,
  input [15:0] wdata, input [NE*$clog2(D)-1:0] raddr, output [NE*16-1:0] rdata);
  reg [15:0] m [0:D-1];
  always @(posedge clk) if (we) m[waddr] <= wdata;
  genvar g; generate for (g=0; g<NE; g=g+1) begin : rp
    assign rdata[g*16 +: 16] = m[raddr[g*$clog2(D) +: $clog2(D)]]; end endgenerate
endmodule

// Same, in latches (common TT trick: ~40% smaller storage)
module imem_latch #(parameter D=64, parameter NE=4) (input clk, input we, input [$clog2(D)-1:0] waddr,
  input [15:0] wdata, input [NE*$clog2(D)-1:0] raddr, output [NE*16-1:0] rdata);
  reg [15:0] m [0:D-1]; reg [15:0] wd_q; reg [D-1:0] wen;
  integer k;
  always @(posedge clk) begin wd_q <= wdata; for (k=0;k<D;k=k+1) wen[k] <= we && (waddr==k); end
  always @* for (k=0;k<D;k=k+1) if (wen[k] && !clk) m[k] = wd_q;
  genvar g; generate for (g=0; g<NE; g=g+1) begin : rp
    assign rdata[g*16 +: 16] = m[raddr[g*$clog2(D) +: $clog2(D)]]; end endgenerate
endmodule

// Host SPI target (oversampled, mode 0) + byte/word framing: cmd, addr, data
module host_spi (input clk, input rst, input sck, input csn, input mosi, output reg miso,
  output reg wr, output reg rd, output reg [7:0] addr, output reg [15:0] wdata, input [15:0] rdata);
  reg [2:0] sck_s; reg [1:0] cs_s; reg [1:0] mo_s; reg [5:0] cnt; reg [31:0] sh; reg [15:0] rsh;
  wire rise = sck_s[2:1]==2'b01, fall = sck_s[2:1]==2'b10, act = !cs_s[1];
  always @(posedge clk) if (rst) begin sck_s<=0; cs_s<=3; mo_s<=0; cnt<=0; sh<=0; wr<=0; rd<=0; miso<=0; addr<=0; wdata<=0; rsh<=0; end
    else begin sck_s <= {sck_s[1:0], sck}; cs_s <= {cs_s[0], csn}; mo_s <= {mo_s[0], mosi};
      wr <= 0; rd <= 0;
      if (!act) cnt <= 0;
      else if (rise) begin sh <= {sh[30:0], mo_s[1]}; cnt <= cnt + 1'b1;
        if (cnt == 15) begin addr <= sh[6:0]; rd <= 1'b1; end
        if (cnt == 31) begin wdata <= {sh[14:0], mo_s[1]}; wr <= sh[31-16]; addr <= addr + 1'b1; cnt <= 16; end end
      else if (fall) begin miso <= rsh[15]; rsh <= {rsh[14:0],1'b0}; end
      if (rd) rsh <= rdata;
    end
endmodule

// Config register file: per engine ~14 x 16-bit regs
module cfg_regs #(parameter NR=64) (input clk, input rst, input we, input [7:0] addr, input [15:0] wdata,
  output [NR*16-1:0] q, output [15:0] rdata);
  reg [15:0] r [0:NR-1]; integer k;
  always @(posedge clk) if (rst) for (k=0;k<NR;k=k+1) r[k] <= 0; else if (we && addr < NR) r[addr] <= wdata;
  genvar g; generate for (g=0; g<NR; g=g+1) begin : o assign q[g*16 +: 16] = r[g]; end endgenerate
  assign rdata = r[addr[$clog2(NR)-1:0]];
endmodule
