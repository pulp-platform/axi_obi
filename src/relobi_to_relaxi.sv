// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Authors:
// - Michael Rogenmoser <michaero@iis.ee.ethz.ch>
// - Chen Wu <chenwu@iis.ee.ethz.ch>
//
// relOBI (croc) to relAXI: obi_to_axi (src/obi_to_axi.sv, the trimmed plain version) with three
// domains between two encoded ports.
//
// - Every OBI request becomes a single-beat AXI transfer with ID 0. A FIFO of {we, aid}
//   (rel_raw_fifo_v3) restores the order between B and R and returns the OBI rid.
// - aw_sent_q and w_sent_q are a rel_tmr_bank. The control logic runs once per domain on the
//   handshake bit of that domain.
// - relOBI and the W/R payload of relAXI use the same Hsiao(39,32) code for a data word, so wdata
//   and rdata pass as received codewords and are never decoded here.
// - The relOBI address is that code too (rel_pkg, one 32-bit chunk) and is decoded per domain
//   (rel_port_rx). we, be and aid are decoded per domain from their relOBI other_ecc.
// - AW, AR and the W metadata are built per domain and encoded by rel_port_tx. B and the R
//   metadata are decoded per domain. The relOBI R fields are encoded per domain and voted.

`include "axi/typedef.svh"
`include "rel_axi/typedef.svh"
`include "rel/tmr.svh"
module relobi_to_relaxi #(
  // OBI configuration of the relOBI port, without optional signals and rready
  parameter obi_pkg::obi_cfg_t ObiCfg       = obi_pkg::ObiDefaultConfig,
  // relOBI port types of ObiCfg (RELOBI_TYPEDEF_ALL_WITH_OPTIONAL) and their optional fields
  parameter type               relobi_req_t = logic,
  parameter type               relobi_rsp_t = logic,
  parameter type               a_optional_t = logic,
  parameter type               r_optional_t = logic,
  parameter int unsigned       AxiIdWidth   = 1,
  parameter int unsigned       AxiUserWidth = 1,
  // Maximum number of outstanding requests
  parameter int unsigned       MaxRequests  = 2,
  // Cycles between two scrubs of a TMR bank (rel_repair_epoch)
  parameter int unsigned       ScrubPeriod  = 64,
  // Derived, do not override
  parameter type aw_chan_t = `AXI_DECL_AW_CHAN_T(logic [ObiCfg.AddrWidth-1:0],
                                                 logic [AxiIdWidth-1:0], logic [AxiUserWidth-1:0]),
  parameter type w_chan_t  = `AXI_DECL_W_CHAN_T(logic [ObiCfg.DataWidth-1:0],
                                                logic [ObiCfg.DataWidth/8-1:0],
                                                logic [AxiUserWidth-1:0]),
  parameter type b_chan_t  = `AXI_DECL_B_CHAN_T(logic [AxiIdWidth-1:0], logic [AxiUserWidth-1:0]),
  parameter type ar_chan_t = `AXI_DECL_AR_CHAN_T(logic [ObiCfg.AddrWidth-1:0],
                                                 logic [AxiIdWidth-1:0], logic [AxiUserWidth-1:0]),
  parameter type r_chan_t  = `AXI_DECL_R_CHAN_T(logic [ObiCfg.DataWidth-1:0],
                                                logic [AxiIdWidth-1:0], logic [AxiUserWidth-1:0]),
  parameter rel_pkg::axi_layout_t Layout = rel_pkg::axi_layout(ObiCfg.AddrWidth, AxiIdWidth,
                                                               ObiCfg.DataWidth, AxiUserWidth),
  parameter type rel_req_t = `REL_AXI_REQ_T(Layout),
  parameter type rel_rsp_t = `REL_AXI_RESP_T(Layout)
) (
  input  logic            clk_i,
  input  logic            rst_ni,
  input  relobi_req_t     obi_req_i,
  output relobi_rsp_t     obi_rsp_o,
  output rel_req_t        axi_req_o,
  input  rel_rsp_t        axi_rsp_i,
  output rel_pkg::fault_t fault_o
);
  if (ObiCfg.OptionalCfg != '0 || ObiCfg.UseRReady) begin : gen_check_obi
    $error("relobi_to_relaxi: OBI optional signals and rready are not supported");
  end
  // The data word code of relOBI (hsiao_ecc) and of relAXI (rel_pkg) agree for 32 bits only
  if (ObiCfg.AddrWidth != 32 || ObiCfg.DataWidth != 32) begin : gen_check_width
    $error("relobi_to_relaxi: only 32-bit OBI address and data are supported");
  end
  // wdata, rdata and addr pass between the two codes unchanged, so their matrices must be equal
  localparam hsiao_ecc_pkg::parity_vec_t HsiaoMatrix = hsiao_ecc_pkg::hsiao_matrix(32, 7);
  for (genvar p = 0; p < 7; p++) begin : gen_check_hsiao
    if (HsiaoMatrix[p][31:0] != rel_pkg::hsiao_mask(p)) begin : gen_mismatch
      $error("relobi_to_relaxi: hsiao_ecc and rel_pkg Hsiao(39,32) rows differ");
    end
  end

  localparam int unsigned AxiSize   = $clog2(ObiCfg.DataWidth / 8);
  localparam int unsigned IdWidth   = (ObiCfg.IdWidth != 0) ? ObiCfg.IdWidth : 1;
  localparam int unsigned WordWidth = rel_pkg::hamming_width(ObiCfg.DataWidth);
  localparam bit [2:0] DefaultProt  = 3'b100; // OBI default is 3'b111
  localparam bit [3:0] DefaultCache = 4'b0010;

  typedef logic [ObiCfg.AddrWidth-1:0]   addr_t;
  typedef logic [ObiCfg.DataWidth/8-1:0] strb_t;
  typedef logic [IdWidth-1:0]            aid_t;
  typedef logic [AxiIdWidth-1:0]         id_t;
  typedef logic [AxiUserWidth-1:0]       user_t;
  // W and R with the data word kept as its codeword
  `AXI_TYPEDEF_W_CHAN_T(tr_w_chan_t, logic [WordWidth-1:0], strb_t, user_t)
  `AXI_TYPEDEF_R_CHAN_T(tr_r_chan_t, logic [WordWidth-1:0], id_t, user_t)

  // Kind and OBI ID of an outstanding request, in issue order
  typedef struct packed {
    logic we;
    aid_t aid;
  } pending_t;

  // relOBI R fields that are encoded per domain and voted
  typedef struct packed {
    aid_t                                                           rid;
    logic                                                           err;
    r_optional_t                                                    r_optional;
    logic [relobi_pkg::relobi_r_other_ecc_width(ObiCfg)-1:0] other_ecc;
  } r_meta_t;

  logic [2:0] scrub;
  rel_repair_epoch #(
    .Period(ScrubPeriod)
  ) i_repair_epoch (
    .clk_i,
    .rst_ni,
    .scrub_o(scrub)
  );

  ////////////////////
  // Port receivers //
  ////////////////////

  addr_t           [2:0] addr;
  rel_pkg::fault_t       addr_fault;
  rel_port_rx #(
    .Layout(rel_pkg::vec(ObiCfg.AddrWidth))
  ) i_addr_rx (
    .cw_i          (obi_req_i.a.addr),
    .data_o        (addr),
    .domain_fault_o(),
    .fault_o       (addr_fault)
  );

  logic [2:0][$bits(b_chan_t)-1:0] b_bits;
  b_chan_t                   [2:0] b;
  rel_pkg::fault_t                 b_fault;
  rel_port_rx #(
    .Layout(Layout.b)
  ) i_b_rx (
    .cw_i          (axi_rsp_i.b),
    .data_o        (b_bits),
    .domain_fault_o(),
    .fault_o       (b_fault)
  );

  tr_r_chan_t      [2:0] r;
  rel_pkg::fault_t       r_fault;
  rel_payload_rx #(
    .T        (r_chan_t),
    .CodeT    (tr_r_chan_t),
    .Read     (1'b1),
    .DataWidth(ObiCfg.DataWidth),
    .Layout   (Layout.r)
  ) i_r_rx (
    .cw_i          (axi_rsp_i.r),
    .data_o        (r),
    .domain_fault_o(),
    .fault_o       (r_fault)
  );

  /////////////
  // Domains //
  /////////////

  logic       [2:0] we;
  strb_t      [2:0] be;
  aid_t       [2:0] aid;
  logic [2:0][1:0]  other_err;  // [0] corrected, [1] uncorrectable
  logic [2:0][1:0]  sent_d, sent_q;  // {aw_sent, w_sent}
  logic       [2:0] sent_en;
  logic       [2:0] gnt, rvalid, err;
  logic       [2:0] aw_valid, w_valid, ar_valid, b_ready, r_ready;
  logic       [2:0] fifo_full, fifo_empty;
  pending_t   [2:0] pending_d, pending_q;
  aw_chan_t   [2:0] aw;
  ar_chan_t   [2:0] ar;
  tr_w_chan_t [2:0] w;
  r_meta_t    [2:0] r_meta;

  for (genvar d = 0; d < 3; d++) begin : gen_domain
    relobi_a_other_decoder #(
      .Cfg         (ObiCfg),
      .a_optional_t(a_optional_t)
    ) i_a_other_dec (
      .we_i        (obi_req_i.a.we),
      .be_i        (obi_req_i.a.be),
      .aid_i       (obi_req_i.a.aid),
      .a_optional_i(obi_req_i.a.a_optional),
      .other_ecc_i (obi_req_i.a.other_ecc),
      .we_o        (we[d]),
      .be_o        (be[d]),
      .aid_o       (aid[d]),
      .a_optional_o(),
      .fault_o     (other_err[d])
    );

    // Control for translating request to the AXI4 `AW`, `W` and `AR` channels.
    always_comb begin : proc_request_control
      aw_valid[d] = 1'b0;
      w_valid[d]  = 1'b0;
      ar_valid[d] = 1'b0;
      // This is also the push signal for the response FIFO.
      gnt[d]      = 1'b0;
      // Bookkeeping about sent write channels.
      sent_d[d]   = sent_q[d];

      if (obi_req_i.req[d] && !fifo_full[d]) begin
        if (!we[d]) begin
          // It is a read request.
          ar_valid[d] = 1'b1;
          gnt[d]      = axi_rsp_i.ar_ready[d];
        end else begin
          // It is a write request, decouple `AW` and `W` channels.
          unique case (sent_q[d])
            2'b00: begin
              // None of the AXI4 writes have been sent yet.
              aw_valid[d] = 1'b1;
              w_valid[d]  = 1'b1;
              unique case ({axi_rsp_i.aw_ready[d], axi_rsp_i.w_ready[d]})
                2'b01:   sent_d[d] = 2'b01;  // W is sent, still needs AW.
                2'b10:   sent_d[d] = 2'b10;  // AW is sent, still needs W.
                2'b11:   gnt[d] = 1'b1;      // Both are transmitted, grant the write request.
                default: ;
              endcase
            end
            2'b10: begin
              // W has to be sent.
              w_valid[d] = 1'b1;
              if (axi_rsp_i.w_ready[d]) begin
                sent_d[d] = 2'b00;
                gnt[d]    = 1'b1;
              end
            end
            2'b01: begin
              // AW has to be sent.
              aw_valid[d] = 1'b1;
              if (axi_rsp_i.aw_ready[d]) begin
                sent_d[d] = 2'b00;
                gnt[d]    = 1'b1;
              end
            end
            default: begin
              // Failsafe go to IDLE.
              sent_d[d] = 2'b00;
            end
          endcase
        end
      end
    end
    assign sent_en[d] = sent_d[d] != sent_q[d];

    always_comb begin : proc_ax
      aw[d]       = '0;
      aw[d].addr  = addr[d];
      aw[d].prot  = DefaultProt;
      aw[d].size  = AxiSize;
      aw[d].burst = axi_pkg::BURST_INCR;
      aw[d].cache = DefaultCache;
      ar[d]       = '0;
      ar[d].addr  = addr[d];
      ar[d].prot  = DefaultProt;
      ar[d].size  = AxiSize;
      ar[d].burst = axi_pkg::BURST_INCR;
      ar[d].cache = DefaultCache;
    end
    // Only the metadata are taken from the domains, the data word is the received codeword
    assign w[d] = '{data: obi_req_i.a.wdata, strb: be[d], last: 1'b1, user: '0};

    assign pending_d[d] = '{we: we[d], aid: aid[d]};

    // Response selection control.
    // If something is in the FIFO, the corresponding channel is ready.
    assign b_ready[d] = ~fifo_empty[d] &  pending_q[d].we;
    assign r_ready[d] = ~fifo_empty[d] & ~pending_q[d].we;
    // Mem response is valid if the handshaking on the respective channel occurs.
    // This serves as the pop signal for the FIFO.
    assign rvalid[d]  = (axi_rsp_i.b_valid[d] & b_ready[d]) | (axi_rsp_i.r_valid[d] & r_ready[d]);
    // Error is taken from the respective channel.
    assign b[d]       = b_bits[d];
    assign err[d]     = pending_q[d].we ?
        (b[d].resp inside {axi_pkg::RESP_SLVERR, axi_pkg::RESP_DECERR}) :
        (r[d].resp inside {axi_pkg::RESP_SLVERR, axi_pkg::RESP_DECERR});

    assign r_meta[d].rid        = pending_q[d].aid;
    assign r_meta[d].err        = err[d];
    assign r_meta[d].r_optional = '0;
    relobi_r_other_encoder #(
      .Cfg         (ObiCfg),
      .r_optional_t(r_optional_t)
    ) i_r_other_enc (
      .rid_i       (r_meta[d].rid),
      .err_i       (r_meta[d].err),
      .r_optional_i(r_meta[d].r_optional),
      .other_ecc_o (r_meta[d].other_ecc)
    );
  end

  logic sent_mm;
  rel_tmr_bank #(
    .Width(2)
  ) i_sent_q (
    .scrub_i   (scrub),
    .clk_i,
    .rst_ni,
    .en_i      (sent_en),
    .d_i       (sent_d),
    .q_o       (sent_q),
    .mismatch_o(sent_mm)
  );

  logic fifo_mm;
  rel_raw_fifo_v3 #(
    .FALL_THROUGH(1'b0),  // No fallthrough for one cycle delay before ready on AXI.
    .DEPTH       (MaxRequests),
    .dtype       (pending_t)
  ) i_fifo_pending (
    .scrub_i   (scrub),
    .clk_i,
    .rst_ni,
    .flush_i   (3'b000),
    .testmode_i(3'b000),
    .full_o    (fifo_full),
    .empty_o   (fifo_empty),
    .usage_o   (),
    .data_i    (pending_d),
    .push_i    (gnt),
    .data_o    (pending_q),
    .pop_i     (rvalid),
    .rel_mm_o  (fifo_mm)
  );

  ////////////////////////
  // Port transmitters //
  ////////////////////////

  rel_pkg::fault_t aw_fault, w_fault, ar_fault;
  rel_port_tx #(
    .Layout(Layout.aw)
  ) i_aw_tx (
    .data_i (aw),
    .cw_o   (axi_req_o.aw),
    .fault_o(aw_fault)
  );
  rel_payload_tx #(
    .T        (w_chan_t),
    .CodeT    (tr_w_chan_t),
    .Read     (1'b0),
    .DataWidth(ObiCfg.DataWidth),
    .Layout   (Layout.w)
  ) i_w_tx (
    .data_i (w),
    .cw_o   (axi_req_o.w),
    .fault_o(w_fault)
  );
  rel_port_tx #(
    .Layout(Layout.ar)
  ) i_ar_tx (
    .data_i (ar),
    .cw_o   (axi_req_o.ar),
    .fault_o(ar_fault)
  );
  assign axi_req_o.aw_valid = aw_valid;
  assign axi_req_o.w_valid  = w_valid;
  assign axi_req_o.ar_valid = ar_valid;
  assign axi_req_o.b_ready  = b_ready;
  assign axi_req_o.r_ready  = r_ready;

  r_meta_t r_meta_voted;
  rel_majority #(
    .Width($bits(r_meta_t))
  ) i_r_meta_vote (
    .in_i (r_meta),
    .out_o(r_meta_voted)
  );
  assign obi_rsp_o.r.rdata      = r[0].data;
  assign obi_rsp_o.r.rid        = r_meta_voted.rid;
  assign obi_rsp_o.r.err        = r_meta_voted.err;
  assign obi_rsp_o.r.r_optional = r_meta_voted.r_optional;
  assign obi_rsp_o.r.other_ecc  = r_meta_voted.other_ecc;
  assign obi_rsp_o.gnt          = gnt;
  assign obi_rsp_o.rvalid       = rvalid;

  ////////////
  // Faults //
  ////////////

  // Status vote of the relOBI other_ecc errors, kept as plain logic as in rel_port_rx
  logic [1:0] other_err_voted;
  assign other_err_voted = (other_err[0] & other_err[1]) | (other_err[0] & other_err[2]) |
                           (other_err[1] & other_err[2]);

  logic hs_mm;
  assign hs_mm = |{`REL_TMR_DIFF(obi_req_i.req), `REL_TMR_DIFF(axi_rsp_i.aw_ready),
                   `REL_TMR_DIFF(axi_rsp_i.w_ready), `REL_TMR_DIFF(axi_rsp_i.ar_ready),
                   `REL_TMR_DIFF(axi_rsp_i.b_valid), `REL_TMR_DIFF(axi_rsp_i.r_valid),
                   `REL_TMR_DIFF(r_meta)};

  assign fault_o = addr_fault | b_fault | r_fault | aw_fault | w_fault | ar_fault |
                   rel_pkg::fault_t'{ecc_ce: other_err_voted[0], ecc_ue: other_err_voted[1],
                                     tmr_mm: hs_mm | sent_mm | fifo_mm};
endmodule
