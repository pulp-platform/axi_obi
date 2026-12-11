// Copyright 2023 ETH Zurich and University of Bologna.
// Solderpad Hardware License, Version 0.51, see LICENSE for details.
// SPDX-License-Identifier: SHL-0.51

// Michael Rogenmoser <michaero@iis.ee.ethz.ch>
// Thomas Benz <tbenz@iis.ee.ethz.ch>

`include "common_cells/registers.svh"

/// AXI4 to OBI, trimmed from axi_obi axi_to_obi and axi_to_detailed_mem_user (205c9bb)
/// to the dora host port: AXI as wide as OBI (one bank), INCR bursts, no ATOPs,
/// no OBI optional signals, no OBI rready, OBI aid and AXI response user tied to 0.
/// Reads and writes are split, each burst is cut into single-beat OBI requests,
/// and the two OBI streams are muxed onto the OBI port.
module axi_to_obi #(
  /// The configuration of the OBI port (output port).
  parameter obi_pkg::obi_cfg_t ObiCfg       = obi_pkg::ObiDefaultConfig,
  /// The request struct of the OBI port
  parameter type               obi_req_t    = logic,
  /// The response struct of the OBI port
  parameter type               obi_rsp_t    = logic,
  /// The A struct of the OBI port
  parameter type               obi_a_chan_t = logic,
  /// The R struct of the OBI port
  parameter type               obi_r_chan_t = logic,
  /// AXI ID Width
  parameter int unsigned       AxiIdWidth   = 0,
  /// Maximum number of outstanding requests per direction
  parameter int unsigned       MaxTrans     = 0,
  /// The request struct of the AXI port
  parameter type               axi_req_t    = logic,
  /// The response struct of the AXI port
  parameter type               axi_rsp_t    = logic
) (
  input  logic     clk_i,
  input  logic     rst_ni,
  input  logic     testmode_i,

  input  axi_req_t axi_req_i,
  output axi_rsp_t axi_rsp_o,

  output obi_req_t obi_req_o,
  input  obi_rsp_t obi_rsp_i
);

  typedef logic [ObiCfg.AddrWidth-1:0]   addr_t;
  typedef logic [ObiCfg.DataWidth-1:0]   data_t;
  typedef logic [ObiCfg.DataWidth/8-1:0] strb_t;
  typedef logic [AxiIdWidth-1:0]         id_t;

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
    data_t wdata;
    strb_t strb;
    logic  we;
  } mem_req_t;

  typedef struct packed {
    data_t data;
    logic  err;
  } mem_rsp_t;

  axi_req_t axi_read_req, axi_write_req;
  axi_rsp_t axi_read_rsp, axi_write_rsp;

  obi_req_t [1:0] obi_reqs; // 0: read, 1: write
  obi_rsp_t [1:0] obi_rsps;

  axi_demux_simple #(
    .AxiIdWidth  ( AxiIdWidth ),
    .AtopSupport ( 1'b1       ),
    .axi_req_t   ( axi_req_t  ),
    .axi_resp_t  ( axi_rsp_t  ),
    .NoMstPorts  ( 2          ),
    .MaxTrans    ( MaxTrans   ),
    .AxiLookBits ( 1          ),
    .UniqueIds   ( 1'b1       )
  ) i_read_write_demux (
    .clk_i,
    .rst_ni,
    .test_i         ( testmode_i ),
    .slv_req_i      ( axi_req_i  ),
    .slv_resp_o     ( axi_rsp_o  ),
    .slv_ar_select_i( 1'b0       ),
    .slv_aw_select_i( 1'b1       ),
    .mst_reqs_o     ( {axi_write_req, axi_read_req} ),
    .mst_resps_i    ( {axi_write_rsp, axi_read_rsp} )
  );

  // ---------
  // Reads
  // ---------
  burst_t        rd_burst_d, rd_burst_q;
  axi_pkg::len_t r_cnt_d,    r_cnt_q;
  addr_t         rd_addr;
  logic          rd_last, rd_valid, rd_ready, ar_ready;

  // Handle reads: one beat per cycle, the AR is accepted with its first beat.
  always_comb begin : proc_read
    ar_ready   = 1'b0;
    rd_burst_d = rd_burst_q;
    r_cnt_d    = r_cnt_q;
    rd_addr    = '0;
    rd_last    = 1'b0;
    rd_valid   = 1'b0;
    // Handle R burst in progress.
    if (r_cnt_q > '0) begin
      rd_addr  = rd_burst_q.addr + axi_pkg::num_bytes(rd_burst_q.size);
      rd_last  = (r_cnt_q == 8'd1);
      rd_valid = 1'b1;
      if (rd_ready) begin
        r_cnt_d--;
        rd_burst_d.addr = rd_addr;
      end
    // Handle new AR if there is one.
    end else if (axi_read_req.ar_valid) begin
      rd_burst_d = '{
        addr: addr_t'(axi_pkg::aligned_addr(axi_read_req.ar.addr, axi_read_req.ar.size)),
        id:   axi_read_req.ar.id,
        size: axi_read_req.ar.size
      };
      rd_addr  = axi_read_req.ar.addr;
      rd_last  = (axi_read_req.ar.len == '0);
      rd_valid = 1'b1;
      if (rd_ready) begin
        r_cnt_d  = axi_read_req.ar.len;
        ar_ready = 1'b1;
      end
    end
  end

  `FFARN(rd_burst_q, rd_burst_d, '0, clk_i, rst_ni)
  `FFARN(r_cnt_q, r_cnt_d, '0, clk_i, rst_ni)

  logic     rd_meta_valid, rd_meta_ready, rd_meta_buf_valid, rd_meta_buf_ready;
  logic     rd_m2s_req_valid, rd_m2s_req_ready, rd_m2s_rsp_valid, rd_m2s_rsp_ready;
  rd_meta_t rd_meta_buf;
  mem_rsp_t rd_m2s_rsp;

  // Fork each beat to the meta data and the memory request.
  stream_fork #(
    .N_OUP ( 32'd2 )
  ) i_rd_fork (
    .clk_i,
    .rst_ni,
    .valid_i ( rd_valid                          ),
    .ready_o ( rd_ready                          ),
    .valid_o ({rd_meta_valid, rd_m2s_req_valid}),
    .ready_i ({rd_meta_ready, rd_m2s_req_ready})
  );

  stream_fifo #(
    .FALL_THROUGH ( 1'b1             ),
    .DEPTH        ( 32'd1 + MaxTrans ),
    .T            ( rd_meta_t        )
  ) i_rd_meta_buf (
    .clk_i,
    .rst_ni,
    .flush_i    ( 1'b0                                       ),
    .testmode_i ( 1'b0                                       ),
    .data_i     ( rd_meta_t'{id: rd_burst_d.id, last: rd_last} ),
    .valid_i    ( rd_meta_valid                              ),
    .ready_o    ( rd_meta_ready                              ),
    .data_o     ( rd_meta_buf                                ),
    .valid_o    ( rd_meta_buf_valid                          ),
    .ready_i    ( rd_meta_buf_ready                          ),
    .usage_o    ( /* unused */                               )
  );

  // Limit the outstanding requests to the response buffer (OBI has no rready).
  mem_req_t rd_mem_req;
  mem_rsp_t rd_mem_rsp;
  logic     rd_mem_req_valid, rd_mem_req_ready, rd_mem_rvalid;

  stream_to_mem #(
    .mem_req_t  ( mem_req_t ),
    .mem_resp_t ( mem_rsp_t ),
    .BufDepth   ( MaxTrans  )
  ) i_rd_stream_to_mem (
    .clk_i,
    .rst_ni,
    .req_i            ( mem_req_t'{addr: rd_addr, wdata: '0, strb: '1, we: 1'b0} ),
    .req_valid_i      ( rd_m2s_req_valid ),
    .req_ready_o      ( rd_m2s_req_ready ),
    .resp_o           ( rd_m2s_rsp       ),
    .resp_valid_o     ( rd_m2s_rsp_valid ),
    .resp_ready_i     ( rd_m2s_rsp_ready ),
    .mem_req_o        ( rd_mem_req       ),
    .mem_req_valid_o  ( rd_mem_req_valid ),
    .mem_req_ready_i  ( rd_mem_req_ready ),
    .mem_resp_i       ( rd_mem_rsp       ),
    .mem_resp_valid_i ( rd_mem_rvalid    )
  );

  // Writes without strobe are held back and answered here.
  mem_to_banks_detailed #(
    .AddrWidth  ( ObiCfg.AddrWidth ),
    .DataWidth  ( ObiCfg.DataWidth ),
    .RUserWidth ( 1                ),
    .NumBanks   ( 1                ),
    .HideStrb   ( 1'b1             ),
    .MaxTrans   ( MaxTrans         ),
    .FifoDepth  ( 2                ),
    .WUserWidth ( 1                )
  ) i_rd_mem_to_banks (
    .clk_i,
    .rst_ni,
    .req_i         ( rd_mem_req_valid       ),
    .gnt_o         ( rd_mem_req_ready       ),
    .addr_i        ( rd_mem_req.addr        ),
    .wdata_i       ( rd_mem_req.wdata       ),
    .strb_i        ( rd_mem_req.strb        ),
    .wuser_i       ( 1'b0                       ),
    .we_i          ( rd_mem_req.we          ),
    .rvalid_o      ( rd_mem_rvalid          ),
    .rdata_o       ( rd_mem_rsp.data        ),
    .ruser_o       ( rd_mem_rsp.err         ),
    .bank_req_o    ( obi_reqs[0].req        ),
    .bank_gnt_i    ( obi_rsps[0].gnt        ),
    .bank_addr_o   ( obi_reqs[0].a.addr     ),
    .bank_wdata_o  ( obi_reqs[0].a.wdata    ),
    .bank_strb_o   ( obi_reqs[0].a.be       ),
    .bank_wuser_o  ( /* unused */               ),
    .bank_we_o     ( obi_reqs[0].a.we       ),
    .bank_rvalid_i ( obi_rsps[0].rvalid     ),
    .bank_rdata_i  ( obi_rsps[0].r.rdata    ),
    .bank_ruser_i  ( obi_rsps[0].r.err      )
  );
  assign obi_reqs[0].a.aid        = '0;
  assign obi_reqs[0].a.a_optional = '0;

  // Join memory read data and meta data into one R beat.
  stream_join #(
    .N_INP ( 32'd2 )
  ) i_rd_join (
    .inp_valid_i ({rd_m2s_rsp_valid, rd_meta_buf_valid}),
    .inp_ready_o ({rd_m2s_rsp_ready, rd_meta_buf_ready}),
    .oup_valid_o ( axi_read_rsp.r_valid                ),
    .oup_ready_i ( axi_read_req.r_ready                )
  );

  assign axi_read_rsp.aw_ready = 1'b0;
  assign axi_read_rsp.w_ready  = 1'b0;
  assign axi_read_rsp.b_valid  = 1'b0;
  assign axi_read_rsp.b        = '0;
  assign axi_read_rsp.ar_ready = ar_ready;
  assign axi_read_rsp.r        = '{
    data: rd_m2s_rsp.data,
    id:   rd_meta_buf.id,
    last: rd_meta_buf.last,
    resp: rd_m2s_rsp.err ? axi_pkg::RESP_SLVERR : axi_pkg::RESP_OKAY,
    user: '0
  };

  // ---------
  // Writes
  // ---------
  burst_t        wr_burst_d, wr_burst_q;
  axi_pkg::len_t w_cnt_d,    w_cnt_q;
  addr_t         wr_addr;
  logic          wr_last, wr_valid, wr_ready, aw_ready, w_ready;

  // Handle writes: one beat per W, the AW is accepted together with its first W.
  always_comb begin : proc_write
    aw_ready   = 1'b0;
    w_ready    = 1'b0;
    wr_burst_d = wr_burst_q;
    w_cnt_d    = w_cnt_q;
    wr_addr    = '0;
    wr_last    = 1'b0;
    wr_valid   = 1'b0;
    // Handle W bursts in progress.
    if (w_cnt_q > '0) begin
      wr_addr = wr_burst_q.addr + axi_pkg::num_bytes(wr_burst_q.size);
      wr_last = (w_cnt_q == 8'd1);
      if (axi_write_req.w_valid) begin
        wr_valid = 1'b1;
        if (wr_ready) begin
          w_ready = 1'b1;
          w_cnt_d--;
          wr_burst_d.addr = wr_addr;
        end
      end
    // Handle new AW if there is one.
    end else if (axi_write_req.aw_valid && axi_write_req.w_valid) begin
      wr_burst_d = '{
        addr: addr_t'(axi_pkg::aligned_addr(axi_write_req.aw.addr, axi_write_req.aw.size)),
        id:   axi_write_req.aw.id,
        size: axi_write_req.aw.size
      };
      wr_addr  = axi_write_req.aw.addr;
      wr_last  = (axi_write_req.aw.len == '0);
      wr_valid = 1'b1;
      if (wr_ready) begin
        w_cnt_d  = axi_write_req.aw.len;
        aw_ready = 1'b1;
        w_ready  = 1'b1;
      end
    end
  end

  `FFARN(wr_burst_q, wr_burst_d, '0, clk_i, rst_ni)
  `FFARN(w_cnt_q, w_cnt_d, '0, clk_i, rst_ni)

  logic     wr_meta_valid, wr_meta_ready, wr_meta_buf_valid, wr_meta_buf_ready;
  logic     wr_m2s_req_valid, wr_m2s_req_ready, wr_m2s_rsp_valid, wr_m2s_rsp_ready;
  logic     wr_join_valid, wr_join_ready;
  wr_meta_t wr_meta_buf;
  mem_rsp_t wr_m2s_rsp;

  stream_fork #(
    .N_OUP ( 32'd2 )
  ) i_wr_fork (
    .clk_i,
    .rst_ni,
    .valid_i ( wr_valid                          ),
    .ready_o ( wr_ready                          ),
    .valid_o ({wr_meta_valid, wr_m2s_req_valid}),
    .ready_i ({wr_meta_ready, wr_m2s_req_ready})
  );

  stream_fifo #(
    .FALL_THROUGH ( 1'b1             ),
    .DEPTH        ( 32'd1 + MaxTrans ),
    .T            ( wr_meta_t        )
  ) i_wr_meta_buf (
    .clk_i,
    .rst_ni,
    .flush_i    ( 1'b0              ),
    .testmode_i ( 1'b0              ),
    .data_i     ( wr_meta_t'{id: wr_burst_d.id, last: wr_last,
                             strb: |axi_write_req.w.strb} ),
    .valid_i    ( wr_meta_valid     ),
    .ready_o    ( wr_meta_ready     ),
    .data_o     ( wr_meta_buf       ),
    .valid_o    ( wr_meta_buf_valid ),
    .ready_i    ( wr_meta_buf_ready ),
    .usage_o    ( /* unused */      )
  );

  // Limit the outstanding requests to the response buffer (OBI has no rready).
  mem_req_t wr_mem_req;
  mem_rsp_t wr_mem_rsp;
  logic     wr_mem_req_valid, wr_mem_req_ready, wr_mem_rvalid;

  stream_to_mem #(
    .mem_req_t  ( mem_req_t ),
    .mem_resp_t ( mem_rsp_t ),
    .BufDepth   ( MaxTrans  )
  ) i_wr_stream_to_mem (
    .clk_i,
    .rst_ni,
    .req_i            ( mem_req_t'{addr: wr_addr, wdata: axi_write_req.w.data,
                                     strb: axi_write_req.w.strb, we: 1'b1} ),
    .req_valid_i      ( wr_m2s_req_valid ),
    .req_ready_o      ( wr_m2s_req_ready ),
    .resp_o           ( wr_m2s_rsp       ),
    .resp_valid_o     ( wr_m2s_rsp_valid ),
    .resp_ready_i     ( wr_m2s_rsp_ready ),
    .mem_req_o        ( wr_mem_req       ),
    .mem_req_valid_o  ( wr_mem_req_valid ),
    .mem_req_ready_i  ( wr_mem_req_ready ),
    .mem_resp_i       ( wr_mem_rsp       ),
    .mem_resp_valid_i ( wr_mem_rvalid    )
  );

  // Writes without strobe are held back and answered here.
  mem_to_banks_detailed #(
    .AddrWidth  ( ObiCfg.AddrWidth ),
    .DataWidth  ( ObiCfg.DataWidth ),
    .RUserWidth ( 1                ),
    .NumBanks   ( 1                ),
    .HideStrb   ( 1'b1             ),
    .MaxTrans   ( MaxTrans         ),
    .FifoDepth  ( 2                ),
    .WUserWidth ( 1                )
  ) i_wr_mem_to_banks (
    .clk_i,
    .rst_ni,
    .req_i         ( wr_mem_req_valid       ),
    .gnt_o         ( wr_mem_req_ready       ),
    .addr_i        ( wr_mem_req.addr        ),
    .wdata_i       ( wr_mem_req.wdata       ),
    .strb_i        ( wr_mem_req.strb        ),
    .wuser_i       ( 1'b0                       ),
    .we_i          ( wr_mem_req.we          ),
    .rvalid_o      ( wr_mem_rvalid          ),
    .rdata_o       ( wr_mem_rsp.data        ),
    .ruser_o       ( wr_mem_rsp.err         ),
    .bank_req_o    ( obi_reqs[1].req        ),
    .bank_gnt_i    ( obi_rsps[1].gnt        ),
    .bank_addr_o   ( obi_reqs[1].a.addr     ),
    .bank_wdata_o  ( obi_reqs[1].a.wdata    ),
    .bank_strb_o   ( obi_reqs[1].a.be       ),
    .bank_wuser_o  ( /* unused */               ),
    .bank_we_o     ( obi_reqs[1].a.we       ),
    .bank_rvalid_i ( obi_rsps[1].rvalid     ),
    .bank_rdata_i  ( obi_rsps[1].r.rdata    ),
    .bank_ruser_i  ( obi_rsps[1].r.err      )
  );
  assign obi_reqs[1].a.aid        = '0;
  assign obi_reqs[1].a.a_optional = '0;

  stream_join #(
    .N_INP ( 32'd2 )
  ) i_wr_join (
    .inp_valid_i ({wr_m2s_rsp_valid, wr_meta_buf_valid}),
    .inp_ready_o ({wr_m2s_rsp_ready, wr_meta_buf_ready}),
    .oup_valid_o ( wr_join_valid                       ),
    .oup_ready_i ( wr_join_ready                       )
  );

  // Only the last beat of a burst answers on B, earlier beats are dropped here.
  assign axi_write_rsp.b_valid = wr_join_valid & wr_meta_buf.last;
  assign wr_join_ready         = wr_meta_buf.last ? axi_write_req.b_ready : 1'b1;

  // Accumulate write errors for a single B response. Beats without strobe are
  // not sent to OBI and their error is ignored.
  logic resp_b_err, next_collect_b_err;
  logic collect_b_err_d, collect_b_err_q;

  assign resp_b_err         = wr_m2s_rsp.err & wr_meta_buf.strb;
  assign next_collect_b_err = collect_b_err_q | resp_b_err;

  always_comb begin
    collect_b_err_d = collect_b_err_q;
    if (wr_join_valid && wr_join_ready) begin
      collect_b_err_d = wr_meta_buf.last ? 1'b0 : next_collect_b_err;
    end
  end

  `FFARN(collect_b_err_q, collect_b_err_d, '0, clk_i, rst_ni)

  assign axi_write_rsp.aw_ready = aw_ready;
  assign axi_write_rsp.w_ready  = w_ready;
  assign axi_write_rsp.b        = '{
    id:   wr_meta_buf.id,
    resp: next_collect_b_err ? axi_pkg::RESP_SLVERR : axi_pkg::RESP_OKAY,
    user: '0
  };
  assign axi_write_rsp.ar_ready = 1'b0;
  assign axi_write_rsp.r_valid  = 1'b0;
  assign axi_write_rsp.r        = '0;

  // ---------
  // OBI port
  // ---------
  obi_mux #(
    .MgrPortObiCfg      ( ObiCfg       ),
    .SbrPortObiCfg      ( ObiCfg       ),
    .sbr_port_obi_req_t ( obi_req_t    ),
    .sbr_port_obi_rsp_t ( obi_rsp_t    ),
    .sbr_port_a_chan_t  ( obi_a_chan_t ),
    .sbr_port_r_chan_t  ( obi_r_chan_t ),
    .mgr_port_obi_req_t ( obi_req_t    ),
    .mgr_port_obi_rsp_t ( obi_rsp_t    ),
    .NumSbrPorts        ( 2            ),
    .NumMaxTrans        ( MaxTrans     ),
    .UseIdForRouting    ( 1'b0         )
  ) i_mux (
    .clk_i,
    .rst_ni,
    .testmode_i,
    .sbr_ports_req_i( obi_reqs  ),
    .sbr_ports_rsp_o( obi_rsps  ),
    .mgr_port_req_o ( obi_req_o ),
    .mgr_port_rsp_i ( obi_rsp_i )
  );

  // pragma translate_off
  `ifndef SYNTHESIS
  `ifndef VERILATOR
    initial begin : proc_assert
      assert (ObiCfg.OptionalCfg == '0) else
          $fatal(1, "OBI optional signals are not supported!");
      assert (!ObiCfg.UseRReady) else $fatal(1, "OBI rready is not supported!");
      assert (ObiCfg.AddrWidth == $bits(axi_req_i.aw.addr)) else
          $fatal(1, "OBI AddrWidth has to match axi_req_i.aw.addr!");
      assert (ObiCfg.DataWidth == $bits(axi_req_i.w.data)) else
          $fatal(1, "OBI DataWidth has to match axi_req_i.w.data!");
      assert (AxiIdWidth == $bits(axi_req_i.aw.id)) else
          $fatal(1, "AxiIdWidth has to match axi_req_i.aw.id!");
      assert (MaxTrans > 32'd0) else $fatal(1, "MaxTrans has to be greater than 0!");
    end
    default disable iff (!rst_ni);
    assume property (@(posedge clk_i)
        axi_req_i.ar_valid && !axi_rsp_o.ar_ready |=> $stable(axi_req_i.ar))
      else $error("AR must remain stable until handshake has happened!");
    assume property (@(posedge clk_i)
        axi_req_i.aw_valid && !axi_rsp_o.aw_ready |=> $stable(axi_req_i.aw))
      else $error("AW must remain stable until handshake has happened!");
    assume property (@(posedge clk_i)
        axi_req_i.w_valid && !axi_rsp_o.w_ready |=> $stable(axi_req_i.w))
      else $error("W must remain stable until handshake has happened!");
    assert property (@(posedge clk_i) axi_req_i.ar_valid && axi_req_i.ar.len > 0 |->
        axi_req_i.ar.burst == axi_pkg::BURST_INCR)
      else $error("Non-incrementing bursts are not supported!");
    assert property (@(posedge clk_i) axi_req_i.aw_valid && axi_req_i.aw.len > 0 |->
        axi_req_i.aw.burst == axi_pkg::BURST_INCR)
      else $error("Non-incrementing bursts are not supported!");
    assert property (@(posedge clk_i) axi_req_i.aw_valid |-> axi_req_i.aw.atop == '0)
      else $error("ATOPs are not supported!");
  `endif
  `endif
  // pragma translate_on
endmodule
