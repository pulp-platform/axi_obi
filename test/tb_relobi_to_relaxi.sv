`include "axi/typedef.svh"
`include "obi/typedef.svh"
`include "rel_axi/typedef.svh"

// Lockstep: relobi_to_relaxi (between relobi_encoder and rel_axi_sbr_codec) vs plain obi_to_axi.
// Flip=1: one random codeword bit of the relOBI request and of the relAXI B/R is flipped every
// cycle; the plain outputs must not change. A flipped data bit reaches one domain uncorrected
// (rel_decode_domains) and is voted out later, so tmr_mm is expected and only checked at Flip=0.
// Inject=1: faults are injected into the DUT from outside (a Questa do file), the fault counters
// are only reported.
module tb_relobi_to_relaxi #(
  parameter int unsigned Cycles = 200000,
  parameter bit          Flip   = 1'b0,
  parameter bit          Inject = 1'b0
);
  localparam obi_pkg::obi_cfg_t MgrCfg = '{
    UseRReady: 1'b0, CombGnt: 1'b0, AddrWidth: 32, DataWidth: 32, IdWidth: 1,
    Integrity: 1'b0, BeFull: 1'b1, OptionalCfg: '0};
  localparam obi_pkg::obi_cfg_t Cfg = obi_pkg::mux_grow_cfg(MgrCfg, 4);
  `OBI_TYPEDEF_DEFAULT_ALL(obi, Cfg)
  `RELOBI_TYPEDEF_ALL_WITH_OPTIONAL(relobi, Cfg, obi_a_optional_t, obi_r_optional_t)
  `AXI_TYPEDEF_ALL(axi, logic [31:0], logic [3:0], logic [31:0], logic [3:0], logic [0:0])
  typedef `REL_AXI_REQ_T(axi_aw_chan_t, axi_w_chan_t, axi_ar_chan_t) rel_req_t;
  typedef `REL_AXI_RESP_T(axi_b_chan_t, axi_r_chan_t) rel_rsp_t;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  obi_req_t req;
  obi_rsp_t rsp_ref, rsp_dut;
  axi_req_t axi_ref, axi_dut;
  axi_resp_t axi_rsp;

  obi_to_axi #(
    .ObiCfg(Cfg), .obi_req_t(obi_req_t), .obi_rsp_t(obi_rsp_t),
    .axi_req_t(axi_req_t), .axi_rsp_t(axi_resp_t), .MaxRequests(2)
  ) i_ref (
    .clk_i(clk), .rst_ni(rst_n), .obi_req_i(req), .obi_rsp_o(rsp_ref), .user_i('0),
    .axi_req_o(axi_ref), .axi_rsp_i(axi_rsp), .axi_rsp_channel_sel(), .axi_rsp_b_user_o(),
    .axi_rsp_r_user_o(), .obi_rsp_user_i('0));

  relobi_req_t rel_obi_req, rel_obi_req_f;
  relobi_rsp_t rel_obi_rsp;
  logic [1:0]  enc_fault;
  relobi_encoder #(
    .Cfg(Cfg), .relobi_req_t(relobi_req_t), .relobi_rsp_t(relobi_rsp_t),
    .obi_req_t(obi_req_t), .obi_rsp_t(obi_rsp_t),
    .a_optional_t(obi_a_optional_t), .r_optional_t(obi_r_optional_t)
  ) i_enc (
    .req_i(req), .rsp_o(rsp_dut), .rel_req_o(rel_obi_req), .rel_rsp_i(rel_obi_rsp),
    .fault_o(enc_fault));

  rel_req_t rel_axi_req;
  rel_rsp_t rel_axi_rsp, rel_axi_rsp_f;
  rel_pkg::fault_t fault;
  relobi_to_relaxi #(
    .ObiCfg(Cfg), .relobi_req_t(relobi_req_t), .relobi_rsp_t(relobi_rsp_t),
    .a_optional_t(obi_a_optional_t), .r_optional_t(obi_r_optional_t),
    .AxiIdWidth(4), .AxiUserWidth(1), .MaxRequests(2)
  ) i_dut (
    .clk_i(clk), .rst_ni(rst_n), .obi_req_i(rel_obi_req_f), .obi_rsp_o(rel_obi_rsp),
    .axi_req_o(rel_axi_req), .axi_rsp_i(rel_axi_rsp_f), .fault_o(fault));

  logic codec_ce, codec_ue;
  rel_axi_sbr_codec #(
    .aw_chan_t(axi_aw_chan_t), .w_chan_t(axi_w_chan_t), .b_chan_t(axi_b_chan_t),
    .ar_chan_t(axi_ar_chan_t), .r_chan_t(axi_r_chan_t), .req_t(axi_req_t), .rsp_t(axi_resp_t),
    .rel_req_t(rel_req_t), .rel_rsp_t(rel_rsp_t)
  ) i_codec (
    .rel_req_i(rel_axi_req), .rel_rsp_o(rel_axi_rsp), .req_o(axi_dut), .rsp_i(axi_rsp),
    .ce_o(codec_ce), .ue_o(codec_ue));

  // Single-bit flips on the codeword parts (not the handshakes)
  relobi_req_t req_mask;
  rel_rsp_t    rsp_mask;
  assign rel_obi_req_f = rel_obi_req ^ req_mask;
  assign rel_axi_rsp_f = rel_axi_rsp ^ rsp_mask;
  int unsigned n_flip_a, n_flip_rsp, n_ce, n_ue, n_mm;
  // Codewords the DUT passes unchanged (wdata and rdata) are decoded only at the receivers in the tb
  int unsigned n_rx_ce, n_rx_ue;
  always @(negedge clk) begin
    req_mask = '0;
    rsp_mask = '0;
    if (Flip && rst_n) begin
      automatic int unsigned bit_a = 3 + $urandom % ($bits(relobi_a_chan_t));
      automatic int unsigned which = $urandom % 2;
      req_mask[bit_a] = 1'b1;  // the a channel sits above req[2:0]
      n_flip_a++;
      if (which == 0) begin
        rsp_mask.b[$urandom % $bits(rsp_mask.b)] = 1'b1;
      end else begin
        rsp_mask.r[$urandom % $bits(rsp_mask.r)] = 1'b1;
      end
      n_flip_rsp++;
    end
  end
  always @(posedge clk) begin
    if (rst_n) begin
      n_ce += fault.ecc_ce;
      n_ue += fault.ecc_ue;
      n_rx_ce += codec_ce + enc_fault[0];
      n_rx_ue += codec_ue + enc_fault[1];
      n_mm += fault.tmr_mm;
    end
  end

  // OBI manager: random requests, held until granted
  int unsigned n_gnt, n_rsp, n_err;
  always @(negedge clk) begin
    if (rst_n && !req.req && ($urandom % 3 == 0)) begin
      req.req     <= 1'b1;
      req.a.addr  <= $urandom;
      req.a.we    <= $urandom % 2;
      req.a.be    <= $urandom;
      req.a.wdata <= $urandom;
      req.a.aid   <= $urandom;
    end
  end
  always @(posedge clk) begin
    if (req.req && rsp_ref.gnt) begin
      req.req <= 1'b0;
      n_gnt++;
    end
    if (rsp_ref.rvalid) n_rsp++;
  end

  // AXI subordinate: random ready, B and R in order per channel with random delay
  int unsigned aw_cnt, w_cnt, b_cnt, ar_cnt, r_cnt;
  always @(negedge clk) begin
    if (rst_n) begin
      axi_rsp.aw_ready <= $urandom % 2;
      axi_rsp.w_ready  <= $urandom % 2;
      axi_rsp.ar_ready <= $urandom % 2;
      if (!axi_rsp.b_valid && b_cnt < aw_cnt && b_cnt < w_cnt && $urandom % 2) begin
        axi_rsp.b_valid <= 1'b1;
        axi_rsp.b.resp  <= $urandom;
        axi_rsp.b.user  <= $urandom;
      end
      if (!axi_rsp.r_valid && r_cnt < ar_cnt && $urandom % 2) begin
        axi_rsp.r_valid <= 1'b1;
        axi_rsp.r.data  <= $urandom;
        axi_rsp.r.resp  <= $urandom;
        axi_rsp.r.last  <= 1'b1;
        axi_rsp.r.user  <= $urandom;
      end
    end
  end
  always @(posedge clk) begin
    if (axi_ref.aw_valid && axi_rsp.aw_ready) aw_cnt++;
    if (axi_ref.w_valid && axi_rsp.w_ready) w_cnt++;
    if (axi_ref.ar_valid && axi_rsp.ar_ready) ar_cnt++;
    if (axi_rsp.b_valid && axi_ref.b_ready) begin axi_rsp.b_valid <= 1'b0; b_cnt++; end
    if (axi_rsp.r_valid && axi_ref.r_ready) begin axi_rsp.r_valid <= 1'b0; r_cnt++; end
  end

  // Compare every cycle
  always @(posedge clk) begin
    if (rst_n) begin
      if (rsp_ref.gnt !== rsp_dut.gnt || rsp_ref.rvalid !== rsp_dut.rvalid ||
          (rsp_ref.rvalid && (rsp_ref.r.rid !== rsp_dut.r.rid ||
                              rsp_ref.r.rdata !== rsp_dut.r.rdata ||
                              rsp_ref.r.err !== rsp_dut.r.err)) ||
          axi_ref.aw_valid !== axi_dut.aw_valid || axi_ref.w_valid !== axi_dut.w_valid ||
          axi_ref.ar_valid !== axi_dut.ar_valid || axi_ref.b_ready !== axi_dut.b_ready ||
          axi_ref.r_ready !== axi_dut.r_ready ||
          (axi_ref.aw_valid && axi_ref.aw !== axi_dut.aw) ||
          (axi_ref.w_valid && axi_ref.w !== axi_dut.w) ||
          (axi_ref.ar_valid && axi_ref.ar !== axi_dut.ar)) begin
        n_err++;
        if (n_err < 10) $error("mismatch at %0t", $time);
      end
    end
  end

  initial begin
    req = '0;
    axi_rsp = '0;
    repeat (5) @(posedge clk);
    rst_n <= 1'b1;
    repeat (Cycles) @(posedge clk);
    $display("relobi_to_relaxi Flip=%0d: gnt %0d rsp %0d aw %0d ar %0d b %0d r %0d mismatches %0d",
             Flip, n_gnt, n_rsp, aw_cnt, ar_cnt, b_cnt, r_cnt, n_err);
    $display("relobi_to_relaxi faults: ce %0d ue %0d tmr_mm %0d flips %0d, at the receivers ce %0d ue %0d",
             n_ce, n_ue, n_mm, n_flip_a, n_rx_ce, n_rx_ue);
    if (n_err == 0 && n_gnt > 1000 &&
        (Inject || (n_ue == 0 && n_rx_ue == 0 &&
                    (Flip ? n_ce > 0 : n_ce == 0 && n_mm == 0 && n_rx_ce == 0))))
      $display("relobi_to_relaxi PASS");
    else
      $display("relobi_to_relaxi FAIL");
    $finish;
  end
endmodule
