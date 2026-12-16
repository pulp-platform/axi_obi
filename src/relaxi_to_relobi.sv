// Copyright 2026 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// Authors:
// - Michael Rogenmoser <michaero@iis.ee.ethz.ch>
// - Thomas Benz <tbenz@iis.ee.ethz.ch>
// - Chen Wu <chenwu@iis.ee.ethz.ch>
//
// relAXI to relOBI (croc): axi_to_obi (src/axi_to_obi.sv, the trimmed plain version) with three
// domains between two encoded ports. Same structure and cycles as the plain version.
//
// - rel_mgr_ingress (DecodeAx) decodes every AW, AR and W field per domain, except the W data word.
//   B and R are encoded back to relAXI there.
// - relOBI and the W/R payload of relAXI use the same Hsiao(39,32) code for a data word, so a W
//   data word and a relOBI rdata pass as received codewords and are never decoded here. The FIFOs
//   on the way store them once (codeword field of rel_raw_fifo_v3) and the OBI mux selects wdata
//   per bit position (rel_mixed_mux), so a fault in the control of one domain reaches at most one
//   bit of a codeword. They leave from domain 0, as in rel_mgr_ingress.
// - The common_cells and obi modules of the plain version are their rel_raw counterparts. The burst
//   registers and the B error collector are rel_tmr_bank.
// - The relOBI address is encoded by rel_port_tx (rel_pkg, one 32-bit chunk). we, be and aid are
//   encoded per domain into their relOBI other_ecc and voted. The relOBI R fields are decoded per
//   domain.
// - Deviations from the upstream axi_to_obi as in the trimmed version: reads drive wdata 0 and
//   be '1, writes never return EXOKAY.

`include "axi/typedef.svh"
`include "rel_axi/typedef.svh"
`include "rel/tmr.svh"
module relaxi_to_relobi #(
  // OBI configuration of the relOBI port, without optional signals and rready
  parameter obi_pkg::obi_cfg_t ObiCfg       = obi_pkg::ObiDefaultConfig,
  // relOBI port types of ObiCfg (RELOBI_TYPEDEF_ALL_WITH_OPTIONAL) and their optional fields
  parameter type               relobi_req_t = logic,
  parameter type               relobi_rsp_t = logic,
  parameter type               a_optional_t = logic,
  parameter type               r_optional_t = logic,
  parameter int unsigned       AxiIdWidth   = 1,
  parameter int unsigned       AxiUserWidth = 1,
  // Maximum number of outstanding requests per direction
  parameter int unsigned       MaxTrans     = 2,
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
  input  logic            testmode_i,
  input  rel_req_t        axi_req_i,
  output rel_rsp_t        axi_rsp_o,
  output relobi_req_t     obi_req_o,
  input  relobi_rsp_t     obi_rsp_i,
  output rel_pkg::fault_t fault_o
);
  if (ObiCfg.OptionalCfg != '0 || ObiCfg.UseRReady) begin : gen_check_obi
    $error("relaxi_to_relobi: OBI optional signals and rready are not supported");
  end
  // The data word code of relOBI (hsiao_ecc) and of relAXI (rel_pkg) agree for 32 bits only
  if (ObiCfg.AddrWidth != 32 || ObiCfg.DataWidth != 32) begin : gen_check_width
    $error("relaxi_to_relobi: only 32-bit OBI address and data are supported");
  end
  if (MaxTrans == 0) begin : gen_check_trans
    $error("relaxi_to_relobi: MaxTrans has to be greater than 0");
  end
  // wdata, rdata and addr pass between the two codes unchanged, so their matrices must be equal
  localparam hsiao_ecc_pkg::parity_vec_t HsiaoMatrix = hsiao_ecc_pkg::hsiao_matrix(32, 7);
  for (genvar p = 0; p < 7; p++) begin : gen_check_hsiao
    if (HsiaoMatrix[p][31:0] != rel_pkg::hsiao_mask(p)) begin : gen_mismatch
      $error("relaxi_to_relobi: hsiao_ecc and rel_pkg Hsiao(39,32) rows differ");
    end
  end

  localparam int unsigned IdWidth   = (ObiCfg.IdWidth != 0) ? ObiCfg.IdWidth : 1;
  localparam int unsigned WordWidth = rel_pkg::hamming_width(ObiCfg.DataWidth);

  typedef logic [ObiCfg.AddrWidth-1:0]   addr_t;
  typedef logic [WordWidth-1:0]          word_t;
  typedef logic [ObiCfg.DataWidth/8-1:0] strb_t;
  typedef logic [IdWidth-1:0]            aid_t;
  typedef logic [AxiIdWidth-1:0]         id_t;
  typedef logic [AxiUserWidth-1:0]       user_t;

  // AXI with the W and R data word kept as its codeword
  `AXI_TYPEDEF_W_CHAN_T(tr_w_chan_t, word_t, strb_t, user_t)
  `AXI_TYPEDEF_R_CHAN_T(tr_r_chan_t, word_t, id_t, user_t)
  `AXI_TYPEDEF_REQ_T(axi_req_t, aw_chan_t, tr_w_chan_t, ar_chan_t)
  `AXI_TYPEDEF_RESP_T(axi_rsp_t, b_chan_t, tr_r_chan_t)

  // Plain OBI with the wdata and rdata word kept as its codeword
  typedef struct packed {
    addr_t       addr;
    logic        we;
    strb_t       be;
    word_t       wdata;
    aid_t        aid;
    a_optional_t a_optional;
  } obi_a_chan_t;
  typedef struct packed {
    word_t       rdata;
    aid_t        rid;
    logic        err;
    r_optional_t r_optional;
  } obi_r_chan_t;
  typedef struct packed {
    obi_a_chan_t a;
    logic        req;
  } obi_req_t;
  typedef struct packed {
    obi_r_chan_t r;
    logic        gnt;
    logic        rvalid;
  } obi_rsp_t;

  // Kept between the beats of a burst.
  typedef struct packed {
    addr_t          addr;
    id_t            id;
    axi_pkg::size_t size;
  } burst_t;

  // Needed to build the R response of a beat.
  typedef struct packed {
    id_t  id;
    logic last;
  } rd_meta_t;

  // Needed to build the B response of a burst.
  typedef struct packed {
    id_t  id;
    logic last;
    logic strb; // beat writes at least one byte
  } wr_meta_t;

  typedef struct packed {
    addr_t addr;
    word_t wdata;
    strb_t strb;
    logic  we;
  } mem_req_t;

  typedef struct packed {
    word_t data;
    logic  err;
  } mem_rsp_t;

  // relOBI A fields that are encoded per domain and voted
  typedef struct packed {
    logic                                                    we;
    strb_t                                                   be;
    aid_t                                                    aid;
    a_optional_t                                             a_optional;
    logic [relobi_pkg::relobi_a_other_ecc_width(ObiCfg)-1:0] other_ecc;
  } a_meta_t;

  logic [2:0] scrub, testmode;
  assign testmode = {3{testmode_i}};

  rel_repair_epoch #(
    .Period(ScrubPeriod)
  ) i_repair_epoch (
    .clk_i,
    .rst_ni,
    .scrub_o(scrub)
  );

  ////////////////
  // AXI ingress //
  ////////////////

  axi_req_t        [2:0] axi_req;
  axi_rsp_t        [2:0] axi_rsp;
  rel_pkg::fault_t       ingress_fault;
  logic                  ingress_hs_mm;

  rel_mgr_ingress #(
    .AddrWidth  (ObiCfg.AddrWidth),
    .IdWidth    (AxiIdWidth),
    .DataWidth  (ObiCfg.DataWidth),
    .UserWidth  (AxiUserWidth),
    .aw_chan_t  (aw_chan_t),
    .w_chan_t   (w_chan_t),
    .b_chan_t   (b_chan_t),
    .ar_chan_t  (ar_chan_t),
    .r_chan_t   (r_chan_t),
    .req_t      (axi_req_t),
    .rsp_t      (axi_rsp_t),
    .tr_w_chan_t(tr_w_chan_t),
    .tr_r_chan_t(tr_r_chan_t),
    .rel_req_t  (rel_req_t),
    .rel_rsp_t  (rel_rsp_t),
    .DecodeAx   (1'b1)
  ) i_ingress (
    .rel_req_i  (axi_req_i),
    .rel_rsp_o  (axi_rsp_o),
    .req_o      (axi_req),
    .rsp_i      (axi_rsp),
    .aw_cw_o    (),
    .ar_cw_o    (),
    .fault_o    (ingress_fault),
    .domain_ue_o(),
    .hs_mm_o    (ingress_hs_mm)
  );

  axi_req_t [2:0] axi_read_req, axi_write_req;
  axi_rsp_t [2:0] axi_read_rsp, axi_write_rsp;
  logic           demux_mm;

  rel_raw_axi_demux_simple #(
    .AxiIdWidth (AxiIdWidth),
    .AtopSupport(1'b1),
    .axi_req_t  (axi_req_t),
    .axi_resp_t (axi_rsp_t),
    .NoMstPorts (2),
    .MaxTrans   (MaxTrans),
    .AxiLookBits(1),
    .UniqueIds  (1'b1),
    .PayloadCode(1'b1)
  ) i_read_write_demux (
    .scrub_i        (scrub),
    .clk_i,
    .rst_ni,
    .test_i         (testmode),
    .slv_req_i      (axi_req),
    .slv_aw_select_i(3'b111),
    .slv_ar_select_i(3'b000),
    .slv_resp_o     (axi_rsp),
    .mst_reqs_o     ({axi_write_req[2], axi_read_req[2], axi_write_req[1], axi_read_req[1],
                      axi_write_req[0], axi_read_req[0]}),
    .mst_resps_i    ({axi_write_rsp[2], axi_read_rsp[2], axi_write_rsp[1], axi_read_rsp[1],
                      axi_write_rsp[0], axi_read_rsp[0]}),
    .rel_mm_o       (demux_mm)
  );

  obi_req_t [2:0][1:0] obi_reqs; // 0: read, 1: write
  obi_rsp_t [2:0][1:0] obi_rsps;

  ///////////
  // Reads //
  ///////////

  burst_t        [2:0] rd_burst_d, rd_burst_next, rd_burst_q;
  axi_pkg::len_t [2:0] r_cnt_d, r_cnt_q;
  addr_t         [2:0] rd_addr;
  logic          [2:0] rd_last, rd_valid, rd_ready, ar_ready, rd_burst_en;
  logic          [2:0] rd_meta_valid, rd_meta_ready, rd_meta_buf_valid, rd_meta_buf_ready;
  logic          [2:0] rd_meta_full, rd_meta_empty, rd_meta_push, rd_meta_pop;
  logic          [2:0] rd_m2s_req_valid, rd_m2s_req_ready, rd_m2s_rsp_valid, rd_m2s_rsp_ready;
  rd_meta_t      [2:0] rd_meta, rd_meta_buf;
  mem_req_t      [2:0] rd_m2s_req, rd_mem_req;
  mem_rsp_t      [2:0] rd_m2s_rsp, rd_mem_rsp;
  logic          [2:0] rd_mem_req_valid, rd_mem_req_ready, rd_mem_rvalid;

  for (genvar d = 0; d < 3; d++) begin : gen_read_domain
    // Handle reads: one beat per cycle, the AR is accepted with its first beat.
    always_comb begin : proc_read
      ar_ready[d]   = 1'b0;
      rd_burst_d[d] = rd_burst_q[d];
      r_cnt_d[d]    = r_cnt_q[d];
      rd_addr[d]    = '0;
      rd_last[d]    = 1'b0;
      rd_valid[d]   = 1'b0;
      // Handle R burst in progress.
      if (r_cnt_q[d] > '0) begin
        rd_addr[d]  = rd_burst_q[d].addr + axi_pkg::num_bytes(rd_burst_q[d].size);
        rd_last[d]  = (r_cnt_q[d] == 8'd1);
        rd_valid[d] = 1'b1;
        if (rd_ready[d]) begin
          r_cnt_d[d]--;
          rd_burst_d[d].addr = rd_addr[d];
        end
      // Handle new AR if there is one.
      end else if (axi_read_req[d].ar_valid) begin
        rd_burst_d[d] = '{
          addr: addr_t'(axi_pkg::aligned_addr(axi_read_req[d].ar.addr, axi_read_req[d].ar.size)),
          id:   axi_read_req[d].ar.id,
          size: axi_read_req[d].ar.size
        };
        rd_addr[d]  = axi_read_req[d].ar.addr;
        rd_last[d]  = (axi_read_req[d].ar.len == '0);
        rd_valid[d] = 1'b1;
        if (rd_ready[d]) begin
          r_cnt_d[d]  = axi_read_req[d].ar.len;
          ar_ready[d] = 1'b1;
        end
      end
    end
    // A bank loads d_i also without en_i (scrub), so it gets the held value unless a beat is
    // accepted. The plain registers take any value then, they are only read after a beat.
    assign rd_burst_en[d]   = rd_valid[d] & rd_ready[d];
    assign rd_burst_next[d] = rd_burst_en[d] ? rd_burst_d[d] : rd_burst_q[d];

    // Meta data buffer (stream_fifo)
    assign rd_meta[d]           = '{id: rd_burst_d[d].id, last: rd_last[d]};
    assign rd_meta_push[d]      = rd_meta_valid[d] & ~rd_meta_full[d];
    assign rd_meta_pop[d]       = rd_meta_buf_ready[d] & ~rd_meta_empty[d];
    assign rd_meta_ready[d]     = ~rd_meta_full[d];
    assign rd_meta_buf_valid[d] = ~rd_meta_empty[d];

    // A read carries the codeword of 0, all bits 0 in this linear code.
    assign rd_m2s_req[d] = '{addr: rd_addr[d], wdata: '0, strb: '1, we: 1'b0};

    assign obi_reqs[d][0].a.aid        = '0;
    assign obi_reqs[d][0].a.a_optional = '0;

    // Join memory read data and meta data into one R beat (stream_join).
    assign axi_read_rsp[d].r_valid = rd_m2s_rsp_valid[d] & rd_meta_buf_valid[d];
    assign rd_m2s_rsp_ready[d]     = axi_read_rsp[d].r_valid & axi_read_req[d].r_ready;
    assign rd_meta_buf_ready[d]    = axi_read_rsp[d].r_valid & axi_read_req[d].r_ready;

    assign axi_read_rsp[d].aw_ready = 1'b0;
    assign axi_read_rsp[d].w_ready  = 1'b0;
    assign axi_read_rsp[d].b_valid  = 1'b0;
    assign axi_read_rsp[d].b        = '0;
    assign axi_read_rsp[d].ar_ready = ar_ready[d];
    assign axi_read_rsp[d].r        = '{
      data: rd_m2s_rsp[d].data,
      id:   rd_meta_buf[d].id,
      last: rd_meta_buf[d].last,
      resp: rd_m2s_rsp[d].err ? axi_pkg::RESP_SLVERR : axi_pkg::RESP_OKAY,
      user: '0
    };
  end

  logic rd_burst_mm, r_cnt_mm, rd_fork_mm, rd_meta_mm, rd_s2m_mm, rd_m2b_mm;

  rel_tmr_bank #(
    .Width($bits(burst_t))
  ) i_rd_burst_q (
    .scrub_i   (scrub),
    .clk_i,
    .rst_ni,
    .en_i      (rd_burst_en),
    .d_i       (rd_burst_next),
    .q_o       (rd_burst_q),
    .mismatch_o(rd_burst_mm)
  );

  rel_tmr_bank #(
    .Width($bits(axi_pkg::len_t))
  ) i_r_cnt_q (
    .scrub_i   (scrub),
    .clk_i,
    .rst_ni,
    .en_i      (rd_burst_en),
    .d_i       (r_cnt_d),
    .q_o       (r_cnt_q),
    .mismatch_o(r_cnt_mm)
  );

  // Fork each beat to the meta data and the memory request.
  rel_raw_stream_fork #(
    .N_OUP(32'd2)
  ) i_rd_fork (
    .scrub_i (scrub),
    .clk_i,
    .rst_ni,
    .valid_i (rd_valid),
    .ready_o (rd_ready),
    .valid_o ({rd_meta_valid[2], rd_m2s_req_valid[2], rd_meta_valid[1], rd_m2s_req_valid[1],
               rd_meta_valid[0], rd_m2s_req_valid[0]}),
    .ready_i ({rd_meta_ready[2], rd_m2s_req_ready[2], rd_meta_ready[1], rd_m2s_req_ready[1],
               rd_meta_ready[0], rd_m2s_req_ready[0]}),
    .rel_mm_o(rd_fork_mm)
  );

  rel_raw_fifo_v3 #(
    .FALL_THROUGH(1'b1),
    .DEPTH       (32'd1 + MaxTrans),
    .dtype       (rd_meta_t)
  ) i_rd_meta_buf (
    .scrub_i   (scrub),
    .clk_i,
    .rst_ni,
    .flush_i   (3'b000),
    .testmode_i(3'b000),
    .full_o    (rd_meta_full),
    .empty_o   (rd_meta_empty),
    .usage_o   (),
    .data_i    (rd_meta),
    .push_i    (rd_meta_push),
    .data_o    (rd_meta_buf),
    .pop_i     (rd_meta_pop),
    .rel_mm_o  (rd_meta_mm)
  );

  // Limit the outstanding requests to the response buffer (OBI has no rready).
  rel_raw_stream_to_mem #(
    .mem_req_t (mem_req_t),
    .mem_resp_t     (mem_rsp_t),
    .BufDepth       (MaxTrans),
    // rdata of rel_raw_mem_to_banks_detailed, one copy in all domains
    .CodeWidth      (WordWidth),
    .CodeOffset     ($bits(mem_rsp_t) - WordWidth),
    .SharedCodeInput(1'b1)
  ) i_rd_stream_to_mem (
    .scrub_i         (scrub),
    .clk_i,
    .rst_ni,
    .req_i           (rd_m2s_req),
    .req_valid_i     (rd_m2s_req_valid),
    .req_ready_o     (rd_m2s_req_ready),
    .resp_o          (rd_m2s_rsp),
    .resp_valid_o    (rd_m2s_rsp_valid),
    .resp_ready_i    (rd_m2s_rsp_ready),
    .mem_req_o       (rd_mem_req),
    .mem_req_valid_o (rd_mem_req_valid),
    .mem_req_ready_i (rd_mem_req_ready),
    .mem_resp_i      (rd_mem_rsp),
    .mem_resp_valid_i(rd_mem_rvalid),
    .rel_mm_o        (rd_s2m_mm)
  );

  rel_raw_mem_to_banks_detailed #(
    .AddrWidth  (ObiCfg.AddrWidth),
    .DataWidth  (ObiCfg.DataWidth),
    .RUserWidth (1),
    .NumBanks   (1),
    .HideStrb   (1'b1),
    .MaxTrans   (MaxTrans),
    .FifoDepth  (2),
    .WUserWidth (1),
    .PayloadCode(1'b1)
  ) i_rd_mem_to_banks (
    .scrub_i      (scrub),
    .clk_i,
    .rst_ni,
    .req_i        (rd_mem_req_valid),
    .gnt_o        (rd_mem_req_ready),
    .addr_i       ({rd_mem_req[2].addr, rd_mem_req[1].addr, rd_mem_req[0].addr}),
    .wdata_i      ({rd_mem_req[2].wdata, rd_mem_req[1].wdata, rd_mem_req[0].wdata}),
    .strb_i       ({rd_mem_req[2].strb, rd_mem_req[1].strb, rd_mem_req[0].strb}),
    .wuser_i      (3'b000),
    .we_i         ({rd_mem_req[2].we, rd_mem_req[1].we, rd_mem_req[0].we}),
    .rvalid_o     (rd_mem_rvalid),
    .rdata_o      ({rd_mem_rsp[2].data, rd_mem_rsp[1].data, rd_mem_rsp[0].data}),
    .ruser_o      ({rd_mem_rsp[2].err, rd_mem_rsp[1].err, rd_mem_rsp[0].err}),
    .bank_req_o   ({obi_reqs[2][0].req, obi_reqs[1][0].req, obi_reqs[0][0].req}),
    .bank_gnt_i   ({obi_rsps[2][0].gnt, obi_rsps[1][0].gnt, obi_rsps[0][0].gnt}),
    .bank_addr_o  ({obi_reqs[2][0].a.addr, obi_reqs[1][0].a.addr, obi_reqs[0][0].a.addr}),
    .bank_wdata_o ({obi_reqs[2][0].a.wdata, obi_reqs[1][0].a.wdata, obi_reqs[0][0].a.wdata}),
    .bank_strb_o  ({obi_reqs[2][0].a.be, obi_reqs[1][0].a.be, obi_reqs[0][0].a.be}),
    .bank_wuser_o (),
    .bank_we_o    ({obi_reqs[2][0].a.we, obi_reqs[1][0].a.we, obi_reqs[0][0].a.we}),
    .bank_rvalid_i({obi_rsps[2][0].rvalid, obi_rsps[1][0].rvalid, obi_rsps[0][0].rvalid}),
    .bank_rdata_i ({obi_rsps[2][0].r.rdata, obi_rsps[1][0].r.rdata, obi_rsps[0][0].r.rdata}),
    .bank_ruser_i ({obi_rsps[2][0].r.err, obi_rsps[1][0].r.err, obi_rsps[0][0].r.err}),
    .rel_mm_o     (rd_m2b_mm)
  );

  ////////////
  // Writes //
  ////////////

  burst_t        [2:0] wr_burst_d, wr_burst_next, wr_burst_q;
  axi_pkg::len_t [2:0] w_cnt_d, w_cnt_q;
  addr_t         [2:0] wr_addr;
  logic          [2:0] wr_last, wr_valid, wr_ready, aw_ready, w_ready, wr_burst_en;
  logic          [2:0] wr_meta_valid, wr_meta_ready, wr_meta_buf_valid, wr_meta_buf_ready;
  logic          [2:0] wr_meta_full, wr_meta_empty, wr_meta_push, wr_meta_pop;
  logic          [2:0] wr_m2s_req_valid, wr_m2s_req_ready, wr_m2s_rsp_valid, wr_m2s_rsp_ready;
  logic          [2:0] wr_join_valid, wr_join_ready;
  wr_meta_t      [2:0] wr_meta, wr_meta_buf;
  mem_req_t      [2:0] wr_m2s_req, wr_mem_req;
  mem_rsp_t      [2:0] wr_m2s_rsp, wr_mem_rsp;
  logic          [2:0] wr_mem_req_valid, wr_mem_req_ready, wr_mem_rvalid;
  logic          [2:0] resp_b_err, next_collect_b_err, collect_b_err_d, collect_b_err_q;
  logic          [2:0] collect_b_err_en;

  for (genvar d = 0; d < 3; d++) begin : gen_write_domain
    // Handle writes: one beat per W, the AW is accepted together with its first W.
    always_comb begin : proc_write
      aw_ready[d]   = 1'b0;
      w_ready[d]    = 1'b0;
      wr_burst_d[d] = wr_burst_q[d];
      w_cnt_d[d]    = w_cnt_q[d];
      wr_addr[d]    = '0;
      wr_last[d]    = 1'b0;
      wr_valid[d]   = 1'b0;
      // Handle W bursts in progress.
      if (w_cnt_q[d] > '0) begin
        wr_addr[d] = wr_burst_q[d].addr + axi_pkg::num_bytes(wr_burst_q[d].size);
        wr_last[d] = (w_cnt_q[d] == 8'd1);
        if (axi_write_req[d].w_valid) begin
          wr_valid[d] = 1'b1;
          if (wr_ready[d]) begin
            w_ready[d] = 1'b1;
            w_cnt_d[d]--;
            wr_burst_d[d].addr = wr_addr[d];
          end
        end
      // Handle new AW if there is one.
      end else if (axi_write_req[d].aw_valid && axi_write_req[d].w_valid) begin
        wr_burst_d[d] = '{
          addr: addr_t'(axi_pkg::aligned_addr(axi_write_req[d].aw.addr,
                                              axi_write_req[d].aw.size)),
          id:   axi_write_req[d].aw.id,
          size: axi_write_req[d].aw.size
        };
        wr_addr[d]  = axi_write_req[d].aw.addr;
        wr_last[d]  = (axi_write_req[d].aw.len == '0);
        wr_valid[d] = 1'b1;
        if (wr_ready[d]) begin
          w_cnt_d[d]  = axi_write_req[d].aw.len;
          aw_ready[d] = 1'b1;
          w_ready[d]  = 1'b1;
        end
      end
    end
    // A bank loads d_i also without en_i (scrub), so it gets the held value unless a beat is
    // accepted. The plain registers take any value then, they are only read after a beat.
    assign wr_burst_en[d]   = wr_valid[d] & wr_ready[d];
    assign wr_burst_next[d] = wr_burst_en[d] ? wr_burst_d[d] : wr_burst_q[d];

    // Meta data buffer (stream_fifo)
    assign wr_meta[d] = '{id: wr_burst_d[d].id, last: wr_last[d],
                          strb: |axi_write_req[d].w.strb};
    assign wr_meta_push[d]      = wr_meta_valid[d] & ~wr_meta_full[d];
    assign wr_meta_pop[d]       = wr_meta_buf_ready[d] & ~wr_meta_empty[d];
    assign wr_meta_ready[d]     = ~wr_meta_full[d];
    assign wr_meta_buf_valid[d] = ~wr_meta_empty[d];

    assign wr_m2s_req[d] = '{addr: wr_addr[d], wdata: axi_write_req[d].w.data,
                             strb: axi_write_req[d].w.strb, we: 1'b1};

    assign obi_reqs[d][1].a.aid        = '0;
    assign obi_reqs[d][1].a.a_optional = '0;

    // Join memory response and meta data (stream_join).
    assign wr_join_valid[d]     = wr_m2s_rsp_valid[d] & wr_meta_buf_valid[d];
    assign wr_m2s_rsp_ready[d]  = wr_join_valid[d] & wr_join_ready[d];
    assign wr_meta_buf_ready[d] = wr_join_valid[d] & wr_join_ready[d];

    // Only the last beat of a burst answers on B, earlier beats are dropped here.
    assign axi_write_rsp[d].b_valid = wr_join_valid[d] & wr_meta_buf[d].last;
    assign wr_join_ready[d]         = wr_meta_buf[d].last ? axi_write_req[d].b_ready : 1'b1;

    // Accumulate write errors for a single B response. Beats without strobe are
    // not sent to OBI and their error is ignored.
    assign resp_b_err[d]         = wr_m2s_rsp[d].err & wr_meta_buf[d].strb;
    assign next_collect_b_err[d] = collect_b_err_q[d] | resp_b_err[d];
    always_comb begin
      collect_b_err_d[d] = collect_b_err_q[d];
      if (wr_join_valid[d] && wr_join_ready[d]) begin
        collect_b_err_d[d] = wr_meta_buf[d].last ? 1'b0 : next_collect_b_err[d];
      end
    end
    assign collect_b_err_en[d] = collect_b_err_d[d] != collect_b_err_q[d];

    assign axi_write_rsp[d].aw_ready = aw_ready[d];
    assign axi_write_rsp[d].w_ready  = w_ready[d];
    assign axi_write_rsp[d].b        = '{
      id:   wr_meta_buf[d].id,
      resp: next_collect_b_err[d] ? axi_pkg::RESP_SLVERR : axi_pkg::RESP_OKAY,
      user: '0
    };
    assign axi_write_rsp[d].ar_ready = 1'b0;
    assign axi_write_rsp[d].r_valid  = 1'b0;
    assign axi_write_rsp[d].r        = '0;
  end

  logic wr_burst_mm, w_cnt_mm, wr_fork_mm, wr_meta_mm, wr_s2m_mm, wr_m2b_mm, collect_b_err_mm;

  rel_tmr_bank #(
    .Width($bits(burst_t))
  ) i_wr_burst_q (
    .scrub_i   (scrub),
    .clk_i,
    .rst_ni,
    .en_i      (wr_burst_en),
    .d_i       (wr_burst_next),
    .q_o       (wr_burst_q),
    .mismatch_o(wr_burst_mm)
  );

  rel_tmr_bank #(
    .Width($bits(axi_pkg::len_t))
  ) i_w_cnt_q (
    .scrub_i   (scrub),
    .clk_i,
    .rst_ni,
    .en_i      (wr_burst_en),
    .d_i       (w_cnt_d),
    .q_o       (w_cnt_q),
    .mismatch_o(w_cnt_mm)
  );

  rel_raw_stream_fork #(
    .N_OUP(32'd2)
  ) i_wr_fork (
    .scrub_i (scrub),
    .clk_i,
    .rst_ni,
    .valid_i (wr_valid),
    .ready_o (wr_ready),
    .valid_o ({wr_meta_valid[2], wr_m2s_req_valid[2], wr_meta_valid[1], wr_m2s_req_valid[1],
               wr_meta_valid[0], wr_m2s_req_valid[0]}),
    .ready_i ({wr_meta_ready[2], wr_m2s_req_ready[2], wr_meta_ready[1], wr_m2s_req_ready[1],
               wr_meta_ready[0], wr_m2s_req_ready[0]}),
    .rel_mm_o(wr_fork_mm)
  );

  rel_raw_fifo_v3 #(
    .FALL_THROUGH(1'b1),
    .DEPTH       (32'd1 + MaxTrans),
    .dtype       (wr_meta_t)
  ) i_wr_meta_buf (
    .scrub_i   (scrub),
    .clk_i,
    .rst_ni,
    .flush_i   (3'b000),
    .testmode_i(3'b000),
    .full_o    (wr_meta_full),
    .empty_o   (wr_meta_empty),
    .usage_o   (),
    .data_i    (wr_meta),
    .push_i    (wr_meta_push),
    .data_o    (wr_meta_buf),
    .pop_i     (wr_meta_pop),
    .rel_mm_o  (wr_meta_mm)
  );

  // Limit the outstanding requests to the response buffer (OBI has no rready).
  rel_raw_stream_to_mem #(
    .mem_req_t (mem_req_t),
    .mem_resp_t     (mem_rsp_t),
    .BufDepth       (MaxTrans),
    .CodeWidth      (WordWidth),
    .CodeOffset     ($bits(mem_rsp_t) - WordWidth),
    .SharedCodeInput(1'b1)
  ) i_wr_stream_to_mem (
    .scrub_i         (scrub),
    .clk_i,
    .rst_ni,
    .req_i           (wr_m2s_req),
    .req_valid_i     (wr_m2s_req_valid),
    .req_ready_o     (wr_m2s_req_ready),
    .resp_o          (wr_m2s_rsp),
    .resp_valid_o    (wr_m2s_rsp_valid),
    .resp_ready_i    (wr_m2s_rsp_ready),
    .mem_req_o       (wr_mem_req),
    .mem_req_valid_o (wr_mem_req_valid),
    .mem_req_ready_i (wr_mem_req_ready),
    .mem_resp_i      (wr_mem_rsp),
    .mem_resp_valid_i(wr_mem_rvalid),
    .rel_mm_o        (wr_s2m_mm)
  );

  // Writes without strobe are held back and answered here.
  rel_raw_mem_to_banks_detailed #(
    .AddrWidth  (ObiCfg.AddrWidth),
    .DataWidth  (ObiCfg.DataWidth),
    .RUserWidth (1),
    .NumBanks   (1),
    .HideStrb   (1'b1),
    .MaxTrans   (MaxTrans),
    .FifoDepth  (2),
    .WUserWidth (1),
    .PayloadCode(1'b1)
  ) i_wr_mem_to_banks (
    .scrub_i      (scrub),
    .clk_i,
    .rst_ni,
    .req_i        (wr_mem_req_valid),
    .gnt_o        (wr_mem_req_ready),
    .addr_i       ({wr_mem_req[2].addr, wr_mem_req[1].addr, wr_mem_req[0].addr}),
    .wdata_i      ({wr_mem_req[2].wdata, wr_mem_req[1].wdata, wr_mem_req[0].wdata}),
    .strb_i       ({wr_mem_req[2].strb, wr_mem_req[1].strb, wr_mem_req[0].strb}),
    .wuser_i      (3'b000),
    .we_i         ({wr_mem_req[2].we, wr_mem_req[1].we, wr_mem_req[0].we}),
    .rvalid_o     (wr_mem_rvalid),
    .rdata_o      ({wr_mem_rsp[2].data, wr_mem_rsp[1].data, wr_mem_rsp[0].data}),
    .ruser_o      ({wr_mem_rsp[2].err, wr_mem_rsp[1].err, wr_mem_rsp[0].err}),
    .bank_req_o   ({obi_reqs[2][1].req, obi_reqs[1][1].req, obi_reqs[0][1].req}),
    .bank_gnt_i   ({obi_rsps[2][1].gnt, obi_rsps[1][1].gnt, obi_rsps[0][1].gnt}),
    .bank_addr_o  ({obi_reqs[2][1].a.addr, obi_reqs[1][1].a.addr, obi_reqs[0][1].a.addr}),
    .bank_wdata_o ({obi_reqs[2][1].a.wdata, obi_reqs[1][1].a.wdata, obi_reqs[0][1].a.wdata}),
    .bank_strb_o  ({obi_reqs[2][1].a.be, obi_reqs[1][1].a.be, obi_reqs[0][1].a.be}),
    .bank_wuser_o (),
    .bank_we_o    ({obi_reqs[2][1].a.we, obi_reqs[1][1].a.we, obi_reqs[0][1].a.we}),
    .bank_rvalid_i({obi_rsps[2][1].rvalid, obi_rsps[1][1].rvalid, obi_rsps[0][1].rvalid}),
    .bank_rdata_i ({obi_rsps[2][1].r.rdata, obi_rsps[1][1].r.rdata, obi_rsps[0][1].r.rdata}),
    .bank_ruser_i ({obi_rsps[2][1].r.err, obi_rsps[1][1].r.err, obi_rsps[0][1].r.err}),
    .rel_mm_o     (wr_m2b_mm)
  );

  rel_tmr_bank #(
    .Width(1)
  ) i_collect_b_err_q (
    .scrub_i   (scrub),
    .clk_i,
    .rst_ni,
    .en_i      (collect_b_err_en),
    .d_i       (collect_b_err_d),
    .q_o       (collect_b_err_q),
    .mismatch_o(collect_b_err_mm)
  );

  //////////////
  // OBI port //
  //////////////

  obi_req_t [2:0] obi_req;
  obi_rsp_t [2:0] obi_rsp;
  logic           mux_mm;

  rel_raw_obi_mux #(
    .MgrPortObiCfg     (ObiCfg),
    .SbrPortObiCfg     (ObiCfg),
    .sbr_port_obi_req_t(obi_req_t),
    .sbr_port_obi_rsp_t(obi_rsp_t),
    .sbr_port_a_chan_t (obi_a_chan_t),
    .sbr_port_r_chan_t (obi_r_chan_t),
    .mgr_port_obi_req_t(obi_req_t),
    .mgr_port_obi_rsp_t(obi_rsp_t),
    .NumSbrPorts       (2),
    .NumMaxTrans       (MaxTrans),
    .UseIdForRouting   (1'b0),
    .WDataCodeWidth    (WordWidth),
    .WDataCodeOffset   ($bits(aid_t) + $bits(a_optional_t))
  ) i_mux (
    .scrub_i        (scrub),
    .clk_i,
    .rst_ni,
    .testmode_i     (testmode),
    .sbr_ports_req_i(obi_reqs),
    .sbr_ports_rsp_o(obi_rsps),
    .mgr_port_req_o (obi_req),
    .mgr_port_rsp_i (obi_rsp),
    .rel_mm_o       (mux_mm)
  );

  // relOBI A: the address is encoded from the three domains, we, be and aid with their other_ecc
  // per domain and voted, the data word codewords are voted.
  addr_t           [2:0] obi_addr;
  a_meta_t         [2:0] a_meta;
  a_meta_t               a_meta_voted;
  logic      [2:0][1:0]  r_other_err;  // [0] corrected, [1] uncorrectable
  rel_pkg::fault_t       addr_fault;

  for (genvar d = 0; d < 3; d++) begin : gen_obi_domain
    assign obi_addr[d]          = obi_req[d].a.addr;
    assign a_meta[d].we         = obi_req[d].a.we;
    assign a_meta[d].be         = obi_req[d].a.be;
    assign a_meta[d].aid        = obi_req[d].a.aid;
    assign a_meta[d].a_optional = obi_req[d].a.a_optional;
    relobi_a_other_encoder #(
      .Cfg         (ObiCfg),
      .a_optional_t(a_optional_t)
    ) i_a_other_enc (
      .we_i        (a_meta[d].we),
      .be_i        (a_meta[d].be),
      .aid_i       (a_meta[d].aid),
      .a_optional_i(a_meta[d].a_optional),
      .other_ecc_o (a_meta[d].other_ecc)
    );

    relobi_r_other_decoder #(
      .Cfg         (ObiCfg),
      .r_optional_t(r_optional_t)
    ) i_r_other_dec (
      .rid_i       (obi_rsp_i.r.rid),
      .err_i       (obi_rsp_i.r.err),
      .r_optional_i(obi_rsp_i.r.r_optional),
      .other_ecc_i (obi_rsp_i.r.other_ecc),
      .rid_o       (obi_rsp[d].r.rid),
      .err_o       (obi_rsp[d].r.err),
      .r_optional_o(obi_rsp[d].r.r_optional),
      .fault_o     (r_other_err[d])
    );
    assign obi_rsp[d].r.rdata = obi_rsp_i.r.rdata;
    assign obi_rsp[d].gnt     = obi_rsp_i.gnt[d];
    assign obi_rsp[d].rvalid  = obi_rsp_i.rvalid[d];

    assign obi_req_o.req[d] = obi_req[d].req;
  end

  rel_port_tx #(
    .Layout(rel_pkg::vec(ObiCfg.AddrWidth))
  ) i_addr_tx (
    .data_i (obi_addr),
    .cw_o   (obi_req_o.a.addr),
    .fault_o(addr_fault)
  );

  rel_majority #(
    .Width($bits(a_meta_t))
  ) i_a_meta_vote (
    .in_i (a_meta),
    .out_o(a_meta_voted)
  );
  // One copy of the codeword in all domains, see the header
  assign obi_req_o.a.wdata      = obi_req[0].a.wdata;
  assign obi_req_o.a.we         = a_meta_voted.we;
  assign obi_req_o.a.be         = a_meta_voted.be;
  assign obi_req_o.a.aid        = a_meta_voted.aid;
  assign obi_req_o.a.a_optional = a_meta_voted.a_optional;
  assign obi_req_o.a.other_ecc  = a_meta_voted.other_ecc;

  ////////////
  // Faults //
  ////////////

  // Status vote of the relOBI other_ecc errors, kept as plain logic as in rel_port_rx
  logic [1:0] r_other_err_voted;
  assign r_other_err_voted = (r_other_err[0] & r_other_err[1]) | (r_other_err[0] & r_other_err[2]) |
                             (r_other_err[1] & r_other_err[2]);

  logic hs_mm;
  assign hs_mm = |{`REL_TMR_DIFF(axi_req_i.aw_valid), `REL_TMR_DIFF(axi_req_i.w_valid),
                   `REL_TMR_DIFF(axi_req_i.b_ready), `REL_TMR_DIFF(axi_req_i.ar_valid),
                   `REL_TMR_DIFF(axi_req_i.r_ready), `REL_TMR_DIFF(obi_rsp_i.gnt),
                   `REL_TMR_DIFF(obi_rsp_i.rvalid), `REL_TMR_DIFF(a_meta)};

  logic raw_mm;
  assign raw_mm = demux_mm | rd_burst_mm | r_cnt_mm | rd_fork_mm | rd_meta_mm | rd_s2m_mm |
                  rd_m2b_mm | wr_burst_mm | w_cnt_mm | wr_fork_mm | wr_meta_mm | wr_s2m_mm |
                  wr_m2b_mm | collect_b_err_mm | mux_mm;

  assign fault_o = ingress_fault | addr_fault |
                   rel_pkg::fault_t'{ecc_ce: r_other_err_voted[0], ecc_ue: r_other_err_voted[1],
                                     tmr_mm: ingress_hs_mm | hs_mm | raw_mm};
endmodule
