// Copyright 2023 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51
//
// rel_raw_obi_mux: obi_mux from obi v0.1.7, with three domains.
//
// - The arbiter is rel_raw_rr_arb_tree and the FIFO of granted ports is rel_raw_fifo_v3.
// - The A and R structs need only the OBI field names, so a wdata or rdata field may carry a
//   codeword. WDataCodeWidth>0: wdata, at WDataCodeOffset in the A struct, is one copy in domain 0
//   and is selected by rel_mixed_mux (SharedCodeWidth of the arbiter), the same in all domains.
// - UseIdForRouting and rready (UseRReady) are not supported. Upstream assertions are not kept.

`include "obi/assign.svh"

module rel_raw_obi_mux #(
  parameter obi_pkg::obi_cfg_t SbrPortObiCfg      = obi_pkg::ObiDefaultConfig,
  parameter obi_pkg::obi_cfg_t MgrPortObiCfg      = SbrPortObiCfg,
  parameter type               sbr_port_obi_req_t = logic,
  parameter type               sbr_port_a_chan_t  = logic,
  parameter type               sbr_port_obi_rsp_t = logic,
  parameter type               sbr_port_r_chan_t  = logic,
  parameter type               mgr_port_obi_req_t = sbr_port_obi_req_t,
  parameter type               mgr_port_obi_rsp_t = sbr_port_obi_rsp_t,
  parameter int unsigned       NumSbrPorts        = 32'd0,
  parameter int unsigned       NumMaxTrans        = 32'd0,
  parameter bit                UseIdForRouting    = 1'b0,
  parameter int unsigned       WDataCodeWidth     = 32'd0,
  parameter int unsigned       WDataCodeOffset    = 32'd0
) (
  input  logic                                    [2:0] scrub_i,
  input  logic                                          clk_i,
  input  logic                                          rst_ni,
  input  logic                                    [2:0] testmode_i,
  input  sbr_port_obi_req_t [2:0][NumSbrPorts-1:0]       sbr_ports_req_i,
  output sbr_port_obi_rsp_t [2:0][NumSbrPorts-1:0]       sbr_ports_rsp_o,
  output mgr_port_obi_req_t                       [2:0] mgr_port_req_o,
  input  mgr_port_obi_rsp_t                       [2:0] mgr_port_rsp_i,
  output logic                                          rel_mm_o
);
  if (NumSbrPorts <= 1) begin : gen_NumSbrPorts_err
    $fatal(1, "unimplemented");
  end
  if (UseIdForRouting || MgrPortObiCfg.UseRReady) begin : gen_check_routing
    $error("rel_raw_obi_mux: UseIdForRouting and rready are not supported");
  end

  localparam int unsigned RequiredExtraIdWidth = cf_math_pkg::idx_width(NumSbrPorts);
  typedef logic [RequiredExtraIdWidth-1:0] idx_t;

  logic             [2:0][NumSbrPorts-1:0] sbr_ports_req, sbr_ports_gnt;
  sbr_port_a_chan_t [2:0][NumSbrPorts-1:0] sbr_ports_a;
  sbr_port_a_chan_t                  [2:0] mgr_port_a_in_sbr;
  idx_t                              [2:0] selected_id, response_id;
  logic                              [2:0] mgr_port_req, mgr_port_gnt, fifo_full, fifo_push;
  logic                              [2:0] fifo_pop;
  logic                                    arb_mm, fifo_mm;
  sbr_port_r_chan_t  [2:0][NumSbrPorts-1:0] sbr_rsp_r;
  logic              [2:0][NumSbrPorts-1:0] sbr_rsp_rvalid;

  for (genvar d = 0; d < 3; d++) begin : gen_domain
    for (genvar i = 0; i < NumSbrPorts; i++) begin : gen_sbr_assign
      assign sbr_ports_req[d][i]          = sbr_ports_req_i[d][i].req;
      assign sbr_ports_a[d][i]            = sbr_ports_req_i[d][i].a;
      assign sbr_ports_rsp_o[d][i].gnt    = sbr_ports_gnt[d][i];
      assign sbr_ports_rsp_o[d][i].r      = sbr_rsp_r[d][i];
      assign sbr_ports_rsp_o[d][i].rvalid = sbr_rsp_rvalid[d][i];
    end

    assign mgr_port_gnt[d]       = mgr_port_rsp_i[d].gnt && ~fifo_full[d];
    assign mgr_port_req_o[d].req = mgr_port_req[d] && ~fifo_full[d];

    if (MgrPortObiCfg.IdWidth > 0 &&
        (MgrPortObiCfg.IdWidth >= SbrPortObiCfg.IdWidth + RequiredExtraIdWidth))
    begin : gen_aid_extend
      always_comb begin
        mgr_port_req_o[d].a.aid = '0;
        `OBI_SET_A_STRUCT(mgr_port_req_o[d].a, mgr_port_a_in_sbr[d])
        mgr_port_req_o[d].a.aid[SbrPortObiCfg.IdWidth + RequiredExtraIdWidth-1:0] =
          {selected_id[d], mgr_port_a_in_sbr[d].aid};
      end
    end else begin : gen_aid_consistent
      always_comb begin
        mgr_port_req_o[d].a.aid = '0;
        `OBI_SET_A_STRUCT(mgr_port_req_o[d].a, mgr_port_a_in_sbr[d])
      end
    end

    assign fifo_push[d] = mgr_port_req_o[d].req && mgr_port_rsp_i[d].gnt;
    assign fifo_pop[d]  = mgr_port_rsp_i[d].rvalid;

    always_comb begin : proc_sbr_rsp
      for (int i = 0; i < NumSbrPorts; i++) begin
        sbr_rsp_r[d][i]      = '0;
        sbr_rsp_rvalid[d][i] = 1'b0;
      end
      `OBI_SET_R_STRUCT(sbr_rsp_r[d][response_id[d]], mgr_port_rsp_i[d].r);
      sbr_rsp_rvalid[d][response_id[d]] = mgr_port_rsp_i[d].rvalid;
    end
  end

  rel_raw_rr_arb_tree #(
    .NumIn    (NumSbrPorts),
    .DataType (sbr_port_a_chan_t),
    .AxiVldRdy(1'b1),
    .LockIn   (1'b1),
    .SharedCodeWidth(WDataCodeWidth),
    .CodeOffset     (WDataCodeOffset)
  ) i_rr_arb (
    .scrub_i,
    .clk_i,
    .rst_ni,
    .flush_i (3'b000),
    .rr_i    ('0),
    .req_i   (sbr_ports_req),
    .gnt_o   (sbr_ports_gnt),
    .data_i  (sbr_ports_a),
    .req_o   (mgr_port_req),
    .gnt_i   (mgr_port_gnt),
    .data_o  (mgr_port_a_in_sbr),
    .idx_o   (selected_id),
    .rel_mm_o(arb_mm)
  );

  rel_raw_fifo_v3 #(
    .FALL_THROUGH(1'b0),
    .DATA_WIDTH  (RequiredExtraIdWidth),
    .DEPTH       (NumMaxTrans)
  ) i_fifo (
    .scrub_i,
    .clk_i,
    .rst_ni,
    .flush_i   (3'b000),
    .testmode_i,
    .full_o    (fifo_full),
    .empty_o   (),
    .usage_o   (),
    .data_i    (selected_id),
    .push_i    (fifo_push),
    .data_o    (response_id),
    .pop_i     (fifo_pop),
    .rel_mm_o  (fifo_mm)
  );

  assign rel_mm_o = arb_mm | fifo_mm;
endmodule
