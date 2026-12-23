`include "axi/typedef.svh"
`include "obi/typedef.svh"
`include "rel_axi/typedef.svh"

// relaxi_to_relobi (between rel_axi_mgr_codec and relobi_decoder) vs plain axi_to_obi. Both sides
// run the same AXI transactions with their own manager and OBI subordinate. The random choices of
// a cycle are drawn once and used by both sides, and the OBI read data and error are functions of
// the address.
// - Always: the OBI reads, OBI writes, AXI R and AXI B of both sides are compared in order.
// - Flip=0: both sides also stay in lockstep and are compared every cycle.
// - Flip=1: one random codeword bit of the relAXI AW, W or AR and of the relOBI R is flipped every
//   cycle. A flipped bit can reach one domain only (rel_decode_domains). Its control then differs,
//   which may delay the DUT or reorder reads against writes, so only the transactions are compared.
//   tmr_mm is expected and only checked at Flip=0.
// - Inject=1: faults are injected into the DUT from outside (a Questa do file). Like Flip=1 only the
//   transactions are compared, and the fault counters are only reported.
module tb_relaxi_to_relobi #(
  parameter int unsigned Cycles = 200000,
  parameter bit          Flip   = 1'b0,
  parameter bit          Inject = 1'b0
);
  localparam int unsigned IdW    = 4;
  localparam int unsigned NumTxn = 20000;  // per direction, more than Cycles can take
  localparam obi_pkg::obi_cfg_t Cfg = '{
    UseRReady: 1'b0, CombGnt: 1'b0, AddrWidth: 32, DataWidth: 32, IdWidth: 1,
    Integrity: 1'b0, BeFull: 1'b1, OptionalCfg: '0};
  `OBI_TYPEDEF_DEFAULT_ALL(obi, Cfg)
  `RELOBI_TYPEDEF_ALL_WITH_OPTIONAL(relobi, Cfg, obi_a_optional_t, obi_r_optional_t)
  `AXI_TYPEDEF_ALL(axi, logic [31:0], logic [IdW-1:0], logic [31:0], logic [3:0], logic [0:0])
  typedef `REL_AXI_REQ_T(axi_aw_chan_t, axi_w_chan_t, axi_ar_chan_t) rel_req_t;
  typedef `REL_AXI_RESP_T(axi_b_chan_t, axi_r_chan_t) rel_rsp_t;

  logic clk = 0, rst_n = 0;
  always #5 clk = ~clk;

  // Side 0: plain axi_to_obi, side 1: the DUT
  axi_req_t  [1:0] axi_req;
  axi_resp_t [1:0] axi_rsp;
  obi_req_t  [1:0] obi_req;
  obi_rsp_t  [1:0] obi_rsp;

  axi_to_obi #(
    .ObiCfg(Cfg), .obi_req_t(obi_req_t), .obi_rsp_t(obi_rsp_t),
    .obi_a_chan_t(obi_a_chan_t), .obi_r_chan_t(obi_r_chan_t),
    .AxiIdWidth(IdW), .MaxTrans(2), .axi_req_t(axi_req_t), .axi_rsp_t(axi_resp_t)
  ) i_ref (
    .clk_i(clk), .rst_ni(rst_n), .testmode_i(1'b0),
    .axi_req_i(axi_req[0]), .axi_rsp_o(axi_rsp[0]), .obi_req_o(obi_req[0]),
    .obi_rsp_i(obi_rsp[0]),
    .req_aw_id_o(), .req_aw_user_o(), .req_w_user_o(),
    .req_write_aid_i('0), .req_write_auser_i('0), .req_write_wuser_i('0),
    .req_ar_id_o(), .req_ar_user_o(), .req_read_aid_i('0), .req_read_auser_i('0),
    .rsp_write_aw_user_o(), .rsp_write_w_user_o(), .rsp_write_bank_strb_o(),
    .rsp_write_rid_o(), .rsp_write_ruser_o(), .rsp_write_last_o(), .rsp_write_hs_o(),
    .rsp_b_user_i('0), .rsp_read_ar_user_o(), .rsp_read_size_enable_o(), .rsp_read_rid_o(),
    .rsp_read_ruser_o(), .rsp_r_user_i('0));

  rel_req_t rel_axi_req, rel_axi_req_f;
  rel_rsp_t rel_axi_rsp;
  logic     codec_ce, codec_ue;
  rel_axi_mgr_codec #(
    .aw_chan_t(axi_aw_chan_t), .w_chan_t(axi_w_chan_t), .b_chan_t(axi_b_chan_t),
    .ar_chan_t(axi_ar_chan_t), .r_chan_t(axi_r_chan_t), .req_t(axi_req_t), .rsp_t(axi_resp_t),
    .rel_req_t(rel_req_t), .rel_rsp_t(rel_rsp_t)
  ) i_codec (
    .req_i(axi_req[1]), .rsp_o(axi_rsp[1]), .rel_req_o(rel_axi_req), .rel_rsp_i(rel_axi_rsp),
    .ce_o(codec_ce), .ue_o(codec_ue));

  relobi_req_t     rel_obi_req;
  relobi_rsp_t     rel_obi_rsp, rel_obi_rsp_f;
  rel_pkg::fault_t fault;
  relaxi_to_relobi #(
    .ObiCfg(Cfg), .relobi_req_t(relobi_req_t), .relobi_rsp_t(relobi_rsp_t),
    .a_optional_t(obi_a_optional_t), .r_optional_t(obi_r_optional_t),
    .AxiIdWidth(IdW), .AxiUserWidth(1), .MaxTrans(2)
  ) i_dut (
    .clk_i(clk), .rst_ni(rst_n), .testmode_i(1'b0),
    .axi_req_i(rel_axi_req_f), .axi_rsp_o(rel_axi_rsp),
    .obi_req_o(rel_obi_req), .obi_rsp_i(rel_obi_rsp_f), .fault_o(fault));

  logic [1:0] dec_fault;
  relobi_decoder #(
    .Cfg(Cfg), .relobi_req_t(relobi_req_t), .relobi_rsp_t(relobi_rsp_t),
    .obi_req_t(obi_req_t), .obi_rsp_t(obi_rsp_t),
    .a_optional_t(obi_a_optional_t), .r_optional_t(obi_r_optional_t)
  ) i_dec (
    .rel_req_i(rel_obi_req), .rel_rsp_o(rel_obi_rsp), .req_o(obi_req[1]), .rsp_i(obi_rsp[1]),
    .fault_o(dec_fault));

  // Single-bit flips on the codeword parts (not the handshakes)
  rel_req_t    req_mask;
  relobi_rsp_t rsp_mask;
  assign rel_axi_req_f = rel_axi_req ^ req_mask;
  assign rel_obi_rsp_f = rel_obi_rsp ^ rsp_mask;
  int unsigned n_flip, n_ce, n_ue, n_mm;
  // Codewords the DUT passes unchanged (W and R data) are decoded only at the receivers in the tb
  int unsigned n_rx_ce, n_rx_ue;
  always @(negedge clk) begin
    req_mask = '0;
    rsp_mask = '0;
    if (Flip && rst_n) begin
      unique case ($urandom % 3)
        0: req_mask.aw[$urandom % $bits(req_mask.aw)] = 1'b1;
        1: req_mask.w[$urandom % $bits(req_mask.w)] = 1'b1;
        2: req_mask.ar[$urandom % $bits(req_mask.ar)] = 1'b1;
      endcase
      rsp_mask.r[$urandom % $bits(rsp_mask.r)] = 1'b1;
      n_flip++;
    end
  end
  always @(posedge clk) begin
    if (rst_n) begin
      n_ce += fault.ecc_ce;
      n_ue += fault.ecc_ue;
      n_mm += fault.tmr_mm;
      n_rx_ce += codec_ce + dec_fault[0];
      n_rx_ue += codec_ue + dec_fault[1];
    end
  end

  // Transactions: random INCR bursts, some W beats without strobe
  axi_ar_chan_t ar_list[NumTxn];
  axi_aw_chan_t aw_list[NumTxn];
  axi_w_chan_t  w_list[$];
  initial begin
    for (int i = 0; i < NumTxn; i++) begin
      ar_list[i]       = '0;
      ar_list[i].id    = $urandom;
      ar_list[i].addr  = $urandom % 2048;
      ar_list[i].len   = $urandom % 8;
      ar_list[i].size  = $urandom % 3;
      ar_list[i].burst = axi_pkg::BURST_INCR;
      aw_list[i]       = '0;
      aw_list[i].id    = $urandom;
      aw_list[i].addr  = $urandom % 2048;
      aw_list[i].len   = $urandom % 8;
      aw_list[i].size  = $urandom % 3;
      aw_list[i].burst = axi_pkg::BURST_INCR;
      for (int b = 0; b <= aw_list[i].len; b++) begin
        w_list.push_back('{data: $urandom, strb: ($urandom % 4 == 0) ? '0 : $urandom,
                           last: b == aw_list[i].len, user: '0});
      end
    end
  end

  // The random choices of a cycle, shared by both sides
  typedef struct packed {
    logic ar, aw, w, b_ready, r_ready, gnt, rvalid;
  } choice_t;
  choice_t choice;
  always @(posedge clk) begin
    choice <= '{ar: $urandom % 4 == 0, aw: $urandom % 4 == 0, w: $urandom % 2,
                b_ready: $urandom % 2, r_ready: $urandom % 2, gnt: $urandom % 2,
                rvalid: $urandom % 2};
  end

  // OBI read data and error of an address
  function automatic logic [31:0] rdata_of(logic [31:0] addr);
    return {addr[15:0] ^ 16'h5a3c, ~addr[15:0]};
  endfunction
  function automatic logic err_of(logic [31:0] addr);
    return addr[6:4] == 3'd5;
  endfunction

  for (genvar s = 0; s < 2; s++) begin : gen_side
    // AXI manager: W follows its AW in order, at most 4 AW ahead of their W
    int unsigned ar_idx, aw_idx, aw_issued, w_idx, w_done;
    always @(negedge clk) begin
      if (rst_n) begin
        if (!axi_req[s].ar_valid && ar_idx < NumTxn && choice.ar) begin
          axi_req[s].ar_valid <= 1'b1;
          axi_req[s].ar       <= ar_list[ar_idx];
        end
        if (!axi_req[s].aw_valid && aw_issued < NumTxn && aw_issued - w_done < 4 && choice.aw) begin
          axi_req[s].aw_valid <= 1'b1;
          axi_req[s].aw       <= aw_list[aw_issued];
          aw_issued++;
        end
        if (!axi_req[s].w_valid && w_done < aw_issued && choice.w) begin
          axi_req[s].w_valid <= 1'b1;
          axi_req[s].w       <= w_list[w_idx];
        end
        axi_req[s].b_ready <= choice.b_ready;
        axi_req[s].r_ready <= choice.r_ready;
      end
    end
    always @(posedge clk) begin
      if (axi_req[s].ar_valid && axi_rsp[s].ar_ready) begin
        axi_req[s].ar_valid <= 1'b0;
        ar_idx++;
      end
      if (axi_req[s].aw_valid && axi_rsp[s].aw_ready) axi_req[s].aw_valid <= 1'b0;
      if (axi_req[s].w_valid && axi_rsp[s].w_ready) begin
        axi_req[s].w_valid <= 1'b0;
        if (axi_req[s].w.last) w_done++;
        w_idx++;
      end
    end

    // OBI subordinate: random grant, in-order responses with random delay
    logic [31:0] pending[$];
    always @(negedge clk) begin
      if (rst_n) begin
        obi_rsp[s].gnt    <= choice.gnt;
        obi_rsp[s].rvalid <= 1'b0;
        if (pending.size() > 0 && choice.rvalid) begin
          obi_rsp[s].rvalid  <= 1'b1;
          obi_rsp[s].r.rdata <= rdata_of(pending[0]);
          obi_rsp[s].r.err   <= err_of(pending[0]);
          obi_rsp[s].r.rid   <= '0;
        end
      end
    end
    always @(posedge clk) begin
      if (obi_rsp[s].rvalid) void'(pending.pop_front());
      if (obi_req[s].req && obi_rsp[s].gnt) pending.push_back(obi_req[s].a.addr);
    end
  end

  // Transactions of both sides, compared in order
  obi_a_chan_t  obi_rd_q[2][$], obi_wr_q[2][$];
  axi_r_chan_t  r_q[2][$];
  axi_b_chan_t  b_q[2][$];
  int unsigned  n_obi_rd, n_obi_wr, n_r, n_rlast, n_b, n_err;
  always @(posedge clk) begin
    if (rst_n) begin
      for (int s = 0; s < 2; s++) begin
        if (obi_req[s].req && obi_rsp[s].gnt) begin
          if (obi_req[s].a.we) obi_wr_q[s].push_back(obi_req[s].a);
          else                 obi_rd_q[s].push_back(obi_req[s].a);
        end
        if (axi_rsp[s].r_valid && axi_req[s].r_ready) r_q[s].push_back(axi_rsp[s].r);
        if (axi_rsp[s].b_valid && axi_req[s].b_ready) b_q[s].push_back(axi_rsp[s].b);
      end
      while (obi_rd_q[0].size() > 0 && obi_rd_q[1].size() > 0) begin
        // Reads carry no data, compare only the address and the request kind
        if (obi_rd_q[0][0].addr !== obi_rd_q[1][0].addr || obi_rd_q[1][0].we !== 1'b0) begin
          n_err++;
          if (n_err < 10) $error("OBI read mismatch at %0t", $time);
        end
        void'(obi_rd_q[0].pop_front());
        void'(obi_rd_q[1].pop_front());
        n_obi_rd++;
      end
      while (obi_wr_q[0].size() > 0 && obi_wr_q[1].size() > 0) begin
        if (obi_wr_q[0][0] !== obi_wr_q[1][0]) begin
          n_err++;
          if (n_err < 10) $error("OBI write mismatch at %0t: %h vs %h", $time, obi_wr_q[0][0], obi_wr_q[1][0]);
        end
        void'(obi_wr_q[0].pop_front());
        void'(obi_wr_q[1].pop_front());
        n_obi_wr++;
      end
      while (r_q[0].size() > 0 && r_q[1].size() > 0) begin
        if (r_q[0][0] !== r_q[1][0]) begin
          n_err++;
          if (n_err < 10) $error("AXI R mismatch at %0t", $time);
        end
        if (r_q[0][0].last) n_rlast++;
        void'(r_q[0].pop_front());
        void'(r_q[1].pop_front());
        n_r++;
      end
      while (b_q[0].size() > 0 && b_q[1].size() > 0) begin
        if (b_q[0][0] !== b_q[1][0]) begin
          n_err++;
          if (n_err < 10) $error("AXI B mismatch at %0t", $time);
        end
        void'(b_q[0].pop_front());
        void'(b_q[1].pop_front());
        n_b++;
      end
    end
  end

  // Flip=0: the same cycles on both sides
  int unsigned n_cycle_err;
  always @(posedge clk) begin
    if (rst_n && !Flip && !Inject) begin
      if (axi_rsp[0].aw_ready !== axi_rsp[1].aw_ready ||
          axi_rsp[0].w_ready !== axi_rsp[1].w_ready ||
          axi_rsp[0].ar_ready !== axi_rsp[1].ar_ready ||
          axi_rsp[0].b_valid !== axi_rsp[1].b_valid ||
          axi_rsp[0].r_valid !== axi_rsp[1].r_valid ||
          (axi_rsp[0].b_valid && axi_rsp[0].b !== axi_rsp[1].b) ||
          (axi_rsp[0].r_valid && axi_rsp[0].r !== axi_rsp[1].r) ||
          obi_req[0].req !== obi_req[1].req ||
          (obi_req[0].req && obi_req[0].a !== obi_req[1].a)) begin
        n_cycle_err++;
        if (n_cycle_err < 10) $error("cycle mismatch at %0t", $time);
      end
    end
  end

  initial begin
    axi_req = '0;
    obi_rsp = '0;
    repeat (5) @(posedge clk);
    rst_n <= 1'b1;
    repeat (Cycles) @(posedge clk);
    $display("relaxi_to_relobi Flip=%0d: obi rd %0d wr %0d, axi r %0d rlast %0d b %0d, mismatches %0d cycle %0d, unmatched b %0d/%0d",
             Flip, n_obi_rd, n_obi_wr, n_r, n_rlast, n_b, n_err, n_cycle_err,
             b_q[0].size(), b_q[1].size());
    $display("relaxi_to_relobi faults: ce %0d ue %0d tmr_mm %0d flips %0d, at the receivers ce %0d ue %0d",
             n_ce, n_ue, n_mm, n_flip, n_rx_ce, n_rx_ue);
    // With flips the sides drift apart in time, but only by some transactions
    if (n_err == 0 && n_cycle_err == 0 && n_b > 1000 && n_rlast > 1000 &&
        b_q[0].size() < 100 && b_q[1].size() < 100 &&
        (Inject || (n_ue == 0 && n_rx_ue == 0 &&
                    (Flip ? n_ce > 0 : n_ce == 0 && n_mm == 0 && n_rx_ce == 0))))
      $display("relaxi_to_relobi PASS");
    else
      $display("relaxi_to_relobi FAIL");
    $finish;
  end
endmodule
