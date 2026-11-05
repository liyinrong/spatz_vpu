// Copyright 2023 ETH Zurich and University of Bologna.
// Licensed under the Apache License, Version 2.0, see LICENSE for details.
// SPDX-License-Identifier: Apache-2.0
//
// Author: Matheus Cavalcante, ETH Zurich
//
// The vector load/store unit is used to load vectors from memory
// and to the vector register file and store them back again.

module spatz_vlsu
  import spatz_pkg::*;
  import rvv_pkg::*;
`ifdef VENTAGLIO
  import vtl_pkg::*;
`endif
  import cf_math_pkg::idx_width; #(
    parameter int unsigned   NrMemPorts         = 1,
    parameter int unsigned   NumRespPorts       = NrMemPorts,
    parameter int unsigned   NrOutstandingLoads = 8,
    // Memory request
    parameter  type          spatz_mem_req_t    = logic,
    parameter  type          spatz_mem_rsp_t    = logic,
    // Dependant parameters. DO NOT CHANGE!
    localparam int  unsigned IdWidth            = idx_width(NrOutstandingLoads)
  ) (
    input  logic                            clk_i,
    input  logic                            rst_ni,
    input  logic                     [31:0] hart_id_i,
    // Spatz request
    input  spatz_req_t                      spatz_req_i,
    input  logic                            spatz_req_valid_i,
    output logic                            spatz_req_ready_o,
    // VLSU response
    output logic                            vlsu_rsp_valid_o,
    output vlsu_rsp_t                       vlsu_rsp_o,
    // Interface with the VRF
    output vrf_addr_t                       vrf_waddr_o,
    output vrf_data_t                       vrf_wdata_o,
    output logic                            vrf_we_o,
    output vrf_be_t                         vrf_wbe_o,
    input  logic                            vrf_wvalid_i,
    output spatz_id_t      [2:0]            vrf_id_o,
    output vrf_addr_t      [1:0]            vrf_raddr_o,
    output logic           [1:0]            vrf_re_o,
    input  vrf_data_t      [1:0]            vrf_rdata_i,
    input  logic           [1:0]            vrf_rvalid_i,
    // Memory Request
    output spatz_mem_req_t [NrMemPorts-1:0] spatz_mem_req_o,
    output logic           [NrMemPorts-1:0] spatz_mem_req_valid_o,
    input  logic           [NrMemPorts-1:0] spatz_mem_req_ready_i,
    //  Memory Response
    input  spatz_mem_rsp_t [NrMemPorts-1:0] spatz_mem_rsp_i,
    input  logic           [NrMemPorts-1:0] spatz_mem_rsp_valid_i,
    // Memory Finished
    output logic                            spatz_mem_finished_o,
    output logic                            spatz_mem_str_finished_o
  );

// Include FF
`include "common_cells/registers.svh"


  ////////////////
  // Parameters //
  ////////////////

  localparam int unsigned MemDataWidth  = ELEN;
  localparam int unsigned MemDataWidthB = MemDataWidth/8;

  // Burst emission requires a memory system that EXPANDS a burst_len>1 request into
  // burst_len responses. Against a plain word-granular memory the VLSU would charge
  // mem_pending by burst_len, receive one beat and wait forever. Default off here:
  // the integration turns it on where its burst adapter is present.
  localparam bit BurstEn =
    `ifdef SPATZ_VLSU_BURST `SPATZ_VLSU_BURST `else 0 `endif;

  localparam int unsigned MaxBurstWords  = spatz_pkg::MaxBurstWords;
  localparam int unsigned BurstLenWidth  = spatz_pkg::BurstLenWidth;
  localparam int unsigned BurstAlignBits = $clog2(MaxBurstWords*MemDataWidthB);

  // Rows a burst of `len` words occupies: ceil(len/NrMemPorts). EVERY lane allocates
  // this many ids, so all reorder buffers advance by the same amount and ONE base id
  // describes the whole burst. Lanes the last row does not reach take a dummy.
  function automatic logic [BurstLenWidth-1:0] burst_rows
      (input logic [BurstLenWidth-1:0] len);
    burst_rows = BurstLenWidth'((len + BurstLenWidth'(NrMemPorts - 1)) >> $clog2(NrMemPorts));
  endfunction

  // Real beats lane `port` receives. Beat k goes to lane k % NrMemPorts, so lane p owns
  // beats p, p+NrMemPorts, ... Differs from burst_rows only on the last row, and that
  // difference is exactly the lane's dummy.
  function automatic logic [BurstLenWidth-1:0] burst_port_share
      (input logic [BurstLenWidth-1:0] len, input int unsigned port);
    if (len > BurstLenWidth'(port))
      burst_port_share = BurstLenWidth'((len - BurstLenWidth'(port) +
                                         BurstLenWidth'(NrMemPorts - 1)) >> $clog2(NrMemPorts));
    else
      burst_port_share = '0;
  endfunction

  // Block reorder-buffer id reservation. 0 = the burst allocator walks its ids one per
  // cycle; 1 = each lane takes its whole window in one cycle.
  localparam int unsigned BlockAlloc =
    `ifdef SPATZ_VLSU_BLOCK_ALLOC `SPATZ_VLSU_BLOCK_ALLOC `else 0 `endif;
  localparam int unsigned BlockWords =
      (BlockAlloc != 0) ? (MaxBurstWords / NrMemPorts) : 1;

  //////////////
  // Typedefs //
  //////////////

  typedef logic [IdWidth-1:0] id_t;
`ifdef VENTAGLIO
  typedef logic [$clog2(NrWordsPerVector*8)+1:0] vreg_elem_t;
`else
  typedef logic [$clog2(NrWordsPerVector*8)-1:0] vreg_elem_t;
`endif

  ///////////////////////
  //  Operation queue  //
  ///////////////////////

  spatz_req_t spatz_req_d;

  spatz_req_t mem_spatz_req;
  logic       mem_spatz_req_valid;
  logic       mem_spatz_req_ready;

  logic spatz_req_ready;

  spill_register #(
    .T(spatz_req_t)
  ) i_operation_queue (
    .clk_i  (clk_i                                          ),
    .rst_ni (rst_ni                                         ),
    .data_i (spatz_req_d                                    ),
    .valid_i(spatz_req_valid_i && spatz_req_i.ex_unit == LSU),
    .ready_o(spatz_req_ready                                ),
    .data_o (mem_spatz_req                                  ),
    .valid_o(mem_spatz_req_valid                            ),
    .ready_i(mem_spatz_req_ready                            )
  );

  // Convert the vl to number of bytes for all element widths
  always_comb begin: proc_spatz_req
    spatz_req_d = spatz_req_i;

    unique case (spatz_req_i.vtype.vsew)
      EW_8: begin
        spatz_req_d.vl     = spatz_req_i.vl;
        spatz_req_d.vstart = spatz_req_i.vstart;
      end
      EW_16: begin
        spatz_req_d.vl     = spatz_req_i.vl << 1;
        spatz_req_d.vstart = spatz_req_i.vstart << 1;
      end
      EW_32: begin
        spatz_req_d.vl     = spatz_req_i.vl << 2;
        spatz_req_d.vstart = spatz_req_i.vstart << 2;
      end
      default: begin
        spatz_req_d.vl     = spatz_req_i.vl << MAXEW;
        spatz_req_d.vstart = spatz_req_i.vstart << MAXEW;
      end
    endcase

`ifdef VENTAGLIO
    // For VLX (Ventaglio indexed load), the effective number of memory beats
    // is reduced by the index width: VL elements packed into an index vector
    // of width `sp_cfg_index_width`. Recompute the byte-VL we feed to the
    // memory stage accordingly.
    if (spatz_req_d.op_vtl.is_load_idx) begin
      unique case (spatz_req_d.op_vtl.sp_cfg.sp_cfg_index_width)
        IDXW_1  : spatz_req_d.vl = spatz_req_i.vl >> 4;
        IDXW_2  : spatz_req_d.vl = spatz_req_i.vl >> 2;
        IDXW_4  : spatz_req_d.vl = spatz_req_i.vl >> 1;
        IDXW_8  : spatz_req_d.vl = spatz_req_i.vl;
        default : spatz_req_d.vl = spatz_req_i.vl;
      endcase
    end
`endif
  end: proc_spatz_req

  // Only do the judgement when we have a valid instruction
  // This is used to protect false triggeering the counter in some corner cases
  // Do we have a strided memory access
  logic mem_is_strided;
  assign mem_is_strided = mem_spatz_req_valid &&
                          ((mem_spatz_req.op == VLSE) || (mem_spatz_req.op == VSSE));

  // Do we have an indexed memory access
  logic mem_is_indexed;
  assign mem_is_indexed = mem_spatz_req_valid &&
                          ((mem_spatz_req.op == VLXE) || (mem_spatz_req.op == VSXE));

  // Use only port 0 for aligned unit-stride vector loads (the burst path). Port 0
  // issues one request covering the whole burst; the beats come back distributed over
  // the lanes by the ordinary word->port rule, so every reorder buffer takes a share.
  logic use_port0_burst_req;
  logic mem_use_port0_burst;
  logic commit_use_port0_burst;
  logic [NrMemPorts-1:0] mem_port_active;
  assign use_port0_burst_req =
      BurstEn &&
      mem_spatz_req.op_mem.is_load &&
      !mem_is_strided &&
      !mem_is_indexed &&
      // Unmasked only. A burst carries no per-element predicate, and the beats are
      // steered by address alone, so a masked operation must take the ordinary path.
      mem_spatz_req.op_mem.vm &&
      (mem_spatz_req.vl >= (2 * MemDataWidthB)) &&
      // The whole transfer must fit in one reorder-buffer batch: a scoreboard-blocked
      // VRF write would otherwise stop the buffers draining between batches. Each lane
      // holds vl/NrMemPorts of the beats, so the ceiling is the whole buffer set.
      (mem_spatz_req.vl <= (NrOutstandingLoads * MemDataWidthB * NrMemPorts)) &&
      (mem_spatz_req.rs1[BurstAlignBits-1:0] == '0) &&
      // vstart must be zero: a word's lane is its element index mod NrMemPorts counted
      // from rs1, and the reply path derives the lane as beat index mod NrMemPorts.
      // Those agree only when the burst starts on a multiple of NrMemPorts.
      (mem_spatz_req.vstart == '0) &&
      // A partial last word goes out on port 0's word path, so its beat lands in lane 0's
      // buffer, while the commit takes each VRF word lane from its own buffer. Burst only
      // when there is no partial last word or it is lane 0's (vl in bytes, as above).
      ((mem_spatz_req.vl[$clog2(MemDataWidthB)-1:0] == '0) ||
       (mem_spatz_req.vl[$clog2(MemDataWidthB) +: $clog2(NrMemPorts)] == '0));
  assign mem_use_port0_burst    = use_port0_burst_req;
  assign commit_use_port0_burst = commit_insn_q.use_port0_burst;
  // In burst mode only port 0 issues; the others take no request of their own.
  assign mem_port_active =
      mem_use_port0_burst ? {{(NrMemPorts-1){1'b0}}, 1'b1} : {NrMemPorts{1'b1}};

  /////////////
  //  State  //
  /////////////

  typedef enum logic [1:0] {
    VLSU_RunningLoad, VLSU_RunningStore, VLSU_ReadingV0_t
  } state_t;
  state_t state_d, state_q;
  `FF(state_q, state_d, VLSU_RunningLoad)


  // Store requests are not allocated in the load ROB, so their outstanding
  // count is not bounded by the load-ID width. Up to
  // NrParallelInstructions vector stores can be in flight, and an e8,m8
  // strided/indexed store can emit MAXVL one-byte requests across the ports.
  localparam int unsigned MaxStoreRequestsPerPort =
      NrParallelInstructions * ((MAXVL + NrMemPorts - 1) / NrMemPorts);
  localparam int unsigned StoreCountWidth = idx_width(MaxStoreRequestsPerPort + 1);
  typedef logic [StoreCountWidth-1:0] store_count_t;

  store_count_t [NrMemPorts-1:0] store_count_q;
  store_count_t [NrMemPorts-1:0] store_count_d;
  logic         [NrMemPorts-1:0] store_req_fire;
  logic         [NrMemPorts-1:0] store_rsp_fire;
  spatz_mem_req_t [NrMemPorts-1:0] spatz_mem_req;
  logic           [NrMemPorts-1:0] spatz_mem_req_valid;
  logic           [NrMemPorts-1:0] spatz_mem_req_ready;

  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_store_count_q
    `FF(store_count_q[port], store_count_d[port], '0)
  end: gen_store_count_q

  always_comb begin: proc_store_count
    store_count_d = store_count_q;

    for (int port = 0; port < NrMemPorts; port++) begin
      unique case ({store_req_fire[port], store_rsp_fire[port]})
        2'b10: store_count_d[port] = store_count_q[port] + 1'b1;
        2'b01: begin
          if (store_count_q[port] != '0)
            store_count_d[port] = store_count_q[port] - 1'b1;
        end
        default:;
      endcase
    end
  end: proc_store_count

  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_store_handshake
    // Count a request as soon as it enters the output spill register. This
    // includes buffered requests when the downstream TCDM port is stalled.
    assign store_req_fire[port] = spatz_mem_req[port].write &&
                                  spatz_mem_req_valid[port] &&
                                  spatz_mem_req_ready[port];
`ifdef MEMPOOL_SPATZ
    assign store_rsp_fire[port] = spatz_mem_rsp_valid_i[port] &&
                                  spatz_mem_rsp_i[port].write;
`else
    // Generic HCI responses do not carry a write flag. Preserve the original
    // assumption that loads and stores do not overlap on a port.
    assign store_rsp_fire[port] = spatz_mem_rsp_valid_i[port] &&
                                  (store_count_q[port] != '0);
`endif
  end: gen_store_handshake

  logic stores_drained;
  assign stores_drained = !(|store_count_q);

`ifndef SYNTHESIS
  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_store_count_assertions
    always_ff @(posedge clk_i) begin
      if (rst_ni) begin
        assert (!(store_rsp_fire[port] && !store_req_fire[port] &&
                  (store_count_q[port] == '0)))
          else $error("Spatz store response arrived with no outstanding request");
        assert (!(store_req_fire[port] && !store_rsp_fire[port] &&
                  (store_count_q[port] == store_count_t'(MaxStoreRequestsPerPort))))
          else $error("Spatz outstanding-store counter overflow");
      end
    end
  end: gen_store_count_assertions
`endif

  //////////////////////
  //  Reorder Buffer  //
  //////////////////////

  typedef logic [int'(MAXEW)-1:0] addr_offset_t;

  elen_t [NrMemPorts-1:0] rob_wdata;
  id_t   [NrMemPorts-1:0] rob_wid;
  logic  [NrMemPorts-1:0] rob_push;
  logic  [NrMemPorts-1:0] rob_rvalid;
  elen_t [NrMemPorts-1:0] rob_rdata;
  logic  [NrMemPorts-1:0] rob_pop;
  id_t   [NrMemPorts-1:0] rob_rid;
  logic  [NrMemPorts-1:0] rob_req_id;
  logic  [NrMemPorts-1:0] rob_req_dummy;
  logic  [NrMemPorts-1:0] rob_dummy;
  // A dummy id carries no data: a valid dummy head is discarded, never consumed.
  logic  [NrMemPorts-1:0] rob_dhead, rob_dvalid;
  assign rob_dhead  = rob_rvalid & rob_dummy;
  assign rob_dvalid = rob_rvalid & ~rob_dummy;
  logic  [NrMemPorts-1:0] rob_id_valid;
  logic  [NrMemPorts-1:0] rob_req_block;
  logic  [NrMemPorts-1:0] rob_blk_req;
  logic  [NrMemPorts-1:0] rob_room_block;
  logic  [NrMemPorts-1:0][idx_width(NrOutstandingLoads):0] rob_block_dummy_cnt;
  // Declared ahead of gen_block_dummy_cnt, which reads it; VCS rejects use before declaration.
  logic  [NrMemPorts-1:0][BurstLenWidth-1:0] burst_len_calc;
  logic                   burst_block_fire;
  logic                   burst_reserved_q, burst_reserved_d;

  // The window a lane reserves is BlockWords wide, but this burst only reaches
  // burst_port_share of it. The buffer marks the trailing ids dummies itself, which is
  // what keeps the lanes level when the window is not filled.
  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_block_dummy_cnt
    assign rob_block_dummy_cnt[port] =
        (BlockWords > 1)
          ? ((idx_width(NrOutstandingLoads)+1)'(BlockWords) -
             (idx_width(NrOutstandingLoads)+1)'(burst_port_share(burst_len_calc[0], port)))
          : '0;
  end : gen_block_dummy_cnt
  id_t   [NrMemPorts-1:0] rob_id;
  logic  [NrMemPorts-1:0] rob_full;
  logic  [NrMemPorts-1:0] rob_empty;

`ifndef SYNTHESIS
`ifdef MEMPOOL_SPATZ
  // Response-channel contract (TeraNoC): the response channel has no usable
  // backpressure, so a response that cannot be accepted is lost forever.
  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_rsp_contract_assertions
    always_ff @(posedge clk_i) begin
      if (rst_ni) begin
        // Dropped response: load data arriving while the FSM cannot push it
        // (only store acknowledgements may arrive outside load states).
        assert (!(spatz_mem_rsp_valid_i[port] && !spatz_mem_rsp_i[port].write &&
                  !(state_q inside {VLSU_RunningLoad, VLSU_ReadingV0_t})))
          else $error("Spatz VLSU dropped a load response (wrong state)");
        // Response-ID integrity: the id round-trips through the request's
        // meta field; the ROB-allocated id zero-extends, so the high bits of
        // a returning id must be zero. A nonzero high bit means the id was
        // corrupted in transit (or the packing overflowed).
        if ($bits(spatz_mem_rsp_i[port].id) > $bits(rob_id[port]))
          assert (!(spatz_mem_rsp_valid_i[port] &&
                    |spatz_mem_rsp_i[port].id[$bits(spatz_mem_rsp_i[port].id)-1:$bits(rob_id[port])]))
            else $error("Spatz VLSU response id corrupted in transit");
      end
    end
  end: gen_rsp_contract_assertions
`endif
`endif

  // The reorder buffer decouples the memory side from the register file side.
  // All elements from one side to the other go through it.
  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_rob
`ifdef MEMPOOL_SPATZ
    // The dummy entries and the block reservation are the burst path's; with no
    // burst requester they stay inert and the buffer behaves exactly as the one it
    // replaces.
    reorder_buffer #(
      .DataWidth (ELEN              ),
      .NumWords  (NrOutstandingLoads),
      .BlockWords(BlockWords        )
    ) i_reorder_buffer (
      .clk_i         (clk_i           ),
      .rst_ni        (rst_ni          ),
      .data_i        (rob_wdata[port] ),
      .id_i          (rob_wid[port]   ),
      .push_i        (rob_push[port]  ),
      .data_o        (rob_rdata[port] ),
      .valid_o       (rob_rvalid[port]),
      .id_read_o     (rob_rid[port]   ),
      .pop_i         (rob_pop[port]   ),
      .id_req_i      (rob_req_id[port]),
      .id_dummy_i    (rob_req_dummy[port]),
      .id_dummy_cnt_i(rob_block_dummy_cnt[port]),
      .dummy_o       (rob_dummy[port] ),
      .id_o          (rob_id[port]    ),
      .id_valid_o    (rob_id_valid[port]),
      .full_o        (rob_full[port]  ),
      .empty_o       (rob_empty[port] ),
      .id_req_block_i(rob_req_block[port]),
      .room_block_o  (rob_room_block[port]),
      .block_mask_o  (/* unused */    )
    );
`else
    fifo_v3 #(
      .DATA_WIDTH(ELEN              ),
      .DEPTH     (NrOutstandingLoads)
    ) i_reorder_buffer (
      .clk_i     (clk_i           ),
      .rst_ni    (rst_ni          ),
      .flush_i   (1'b0            ),
      .testmode_i(1'b0            ),
      .data_i    (rob_wdata[port] ),
      .push_i    (rob_push[port]  ),
      .data_o    (rob_rdata[port] ),
      .pop_i     (rob_pop[port]   ),
      .full_o    (rob_full[port]  ),
      .empty_o   (rob_empty[port] ),
      .usage_o   (/* Unused */    )
    );
    assign rob_rvalid[port] = !rob_empty[port];
`endif
  end: gen_rob

  //////////////////////
  //  Memory request  //
  //////////////////////

  // Signal when a new instruction starts in the memory stage
  logic mem_insn_start;
  // Signal when a new instruction starts in the VRF/commit stage
  logic commit_insn_start;

  // Is the memory operation valid and are we at the last one?
  logic [NrMemPorts-1:0] mem_operation_valid, mem_idx_vrf_fetch_pending;
  logic [NrMemPorts-1:0] mem_operation_last;

  // For each memory port we count how many elements we have already loaded/stored.
  // Multiple counters are needed all memory ports can work independent of each other.
  vlen_t [N_FU-1:0]       mem_counter_max;
  logic  [NrMemPorts-1:0] mem_counter_en;
  logic  [NrMemPorts-1:0] mem_counter_load;
  vlen_t [NrMemPorts-1:0] mem_counter_delta;
  vlen_t [NrMemPorts-1:0] mem_counter_d;
  vlen_t [NrMemPorts-1:0] mem_counter_q;
  logic  [NrMemPorts-1:0] mem_port_finished_q;
  vlen_t [NrMemPorts-1:0] active_mem_counter;

  vlen_t [NrMemPorts-1:0] mem_idx_counter_delta;
  vlen_t [NrMemPorts-1:0] mem_idx_counter_d;
  vlen_t [NrMemPorts-1:0] mem_idx_counter_q;


  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_mem_counters
    delta_counter #(
      .WIDTH($bits(vlen_t))
    ) i_delta_counter_mem (
      .clk_i     (clk_i                  ),
      .rst_ni    (rst_ni                 ),
      .clear_i   (1'b0                   ),
      .en_i      (mem_counter_en[port]   ),
      .load_i    (mem_counter_load[port] ),
      .down_i    (1'b0                   ), // We always count up
      .delta_i   (mem_counter_delta[port]),
      .d_i       (mem_counter_d[port]    ),
      .q_o       (mem_counter_q[port]    ),
      .overflow_o(/* Unused */           )
    );

    delta_counter #(
      .WIDTH($bits(vlen_t))
    ) i_delta_counter_mem_idx (
      .clk_i     (clk_i                      ),
      .rst_ni    (rst_ni                     ),
      .clear_i   (1'b0                       ),
      .en_i      (mem_counter_en[port]       ),
      .load_i    (mem_counter_load[port]     ),
      .down_i    (1'b0                       ), // We always count up
      .delta_i   (mem_idx_counter_delta[port]),
      .d_i       (mem_idx_counter_d[port]    ),
      .q_o       (mem_idx_counter_q[port]    ),
      .overflow_o(/* Unused */               )
    );

    assign active_mem_counter[port] = mem_insn_start ? mem_counter_d[port] : mem_counter_q[port];
    assign mem_port_finished_q[port] = mem_spatz_req_valid && (active_mem_counter[port] == mem_counter_max[port]);
  end: gen_mem_counters

  // Did we finish an instruction?
  logic vlsu_finished_req;

  // Did the current instruction finished the memory requests?
  logic [NrParallelInstructions-1:0] mem_insn_finished_q, mem_insn_finished_d;
  `FF(mem_insn_finished_q, mem_insn_finished_d, '0)

  // Is the current instruction pending?
  logic [NrParallelInstructions-1:0] mem_insn_pending_q, mem_insn_pending_d;
  `FF(mem_insn_pending_q, mem_insn_pending_d, '0)

  // Is there are pending write request to be sent to the memory
  logic write_pending;

  ///////////////////
  //  VRF request  //
  ///////////////////

  typedef struct packed {
    spatz_id_t id;

    vreg_t vd;
    vew_e vsew;

    vlen_t vl;
    vlen_t vstart;
    logic [2:0] rs1;

    logic vm;
    logic is_load;
    logic is_strided;
    logic is_indexed;
    logic use_port0_burst;
  } commit_metadata_t;

  commit_metadata_t commit_insn_d;
  logic             commit_insn_push;
  commit_metadata_t commit_insn_q;
  logic             commit_insn_pop;
  logic             commit_insn_empty, commit_insn_full;
  logic             commit_insn_valid;

  fifo_v3 #(
    .DEPTH       (NrParallelInstructions),
    .FALL_THROUGH(1'b1                  ),
    .dtype       (commit_metadata_t     )
  ) i_fifo_commit_insn (
    .clk_i     (clk_i            ),
    .rst_ni    (rst_ni           ),
    .flush_i   (1'b0             ),
    .testmode_i(1'b0             ),
    .data_i    (commit_insn_d    ),
    .push_i    (commit_insn_push ),
    .full_o    (commit_insn_full ),
    .data_o    (commit_insn_q    ),
    .empty_o   (commit_insn_empty),
    .pop_i     (commit_insn_pop  ),
    .usage_o   (/* Unused */     )
  );

  assign commit_insn_valid = !commit_insn_empty;
  assign commit_insn_d     = '{
      id        : mem_spatz_req.id,
      vd        : mem_spatz_req.vd,
      vsew      : mem_spatz_req.vtype.vsew,
      vl        : mem_spatz_req.vl,
      vstart    : mem_spatz_req.vstart,
      rs1       : mem_spatz_req.rs1[2:0],
      vm        : mem_spatz_req.op_mem.vm,
      is_load   : mem_spatz_req.op_mem.is_load,
      is_strided: mem_is_strided,
      is_indexed: mem_is_indexed,
      use_port0_burst: use_port0_burst_req
  };

  assign spatz_req_ready_o = spatz_req_ready & !commit_insn_full;

  always_comb begin: queue_control
    // Maintain state
    mem_insn_finished_d = mem_insn_finished_q;
    mem_insn_pending_d  = mem_insn_pending_q;

    // Do not ack anything
    mem_spatz_req_ready = 1'b0;

    // Do not push anything to the metadata queue
    commit_insn_push = 1'b0;

    // Did we start a new instruction?
    if (mem_insn_start) begin
      mem_insn_pending_d[mem_spatz_req.id] = 1'b1;
      commit_insn_push                     = 1'b1;
    end

    // Did an instruction finished its requests?
    if (&mem_port_finished_q & !write_pending & !mem_insn_start) begin
      mem_insn_finished_d[mem_spatz_req.id] = 1'b1;
      mem_spatz_req_ready                   = 1'b1;
    end

    // Did we acknowledge the end of an instruction?
    if (vlsu_rsp_valid_o) begin
      mem_insn_finished_d[vlsu_rsp_o.id] = 1'b0;
      mem_insn_pending_d[vlsu_rsp_o.id]  = 1'b0;
    end else if (vlsu_finished_req && !commit_insn_q.is_load && commit_insn_q.vl == '0) begin
      // Clear pending ID in VLSU without responding to the Controller
      mem_insn_finished_d[commit_insn_q.id] = 1'b0;
      mem_insn_pending_d[commit_insn_q.id]  = 1'b0;
    end
  end

  // Signal when a new instruction starts in the memory stage
  assign mem_insn_start = mem_spatz_req_valid && !mem_insn_pending_q[mem_spatz_req.id] && !commit_insn_full;

  // For each FU that we have, count how many elements we have already loaded/stored.
  // Multiple counters are necessary for the case where not every single FU will
  // receive the same number of elements to work through.
  vlen_t [N_FU-1:0]       commit_counter_max;
  logic  [N_FU-1:0]       commit_counter_en;
  logic  [N_FU-1:0]       commit_counter_load;
  vlen_t [N_FU-1:0]       commit_counter_delta;
  vlen_t [N_FU-1:0]       commit_counter_d;
  vlen_t [N_FU-1:0]       commit_counter_q;
  vlen_t [N_FU-1:0]       active_commit_counter;
  logic  [NrMemPorts-1:0] commit_finished_q;
  logic  [NrMemPorts-1:0] commit_finished_d;

  for (genvar fu = 0; fu < N_FU; fu++) begin: gen_vreg_counters
    delta_counter #(
      .WIDTH($bits(vlen_t))
    ) i_delta_counter_vreg (
      .clk_i     (clk_i                   ),
      .rst_ni    (rst_ni                  ),
      .clear_i   (1'b0                    ),
      .en_i      (commit_counter_en[fu]   ),
      .load_i    (commit_counter_load[fu] ),
      .down_i    (1'b0                    ), // We always count up
      .delta_i   (commit_counter_delta[fu]),
      .d_i       (commit_counter_d[fu]    ),
      .q_o       (commit_counter_q[fu]    ),
      .overflow_o(/* Unused */            )
    );

    assign active_commit_counter[fu] = commit_insn_start ? commit_counter_d[fu] : commit_counter_q[fu];
    assign commit_finished_q[fu] = commit_insn_valid && (active_commit_counter[fu] == commit_counter_max[fu]);
    assign commit_finished_d[fu] = commit_insn_valid && ((active_commit_counter[fu] + commit_counter_delta[fu]) == commit_counter_max[fu]);
  end: gen_vreg_counters

  ////////////////////////
  // Address Generation //
  ////////////////////////

  elen_t [NrMemPorts-1:0] mem_req_addr;

  vrf_addr_t vd_vreg_addr;
  vrf_addr_t vs2_vreg_addr;
  vrf_addr_t v0_t_vreg_addr_lo, v0_t_vreg_addr_hi;

  // Current element index and byte index that are being accessed at the register file
  vreg_elem_t vd_elem_id;
  vreg_elem_t vs2_elem_id_d, vs2_elem_id_q;
  `FF(vs2_elem_id_q, vs2_elem_id_d, '0)

  // Which VRF word of the index vector each port needs right now
  vreg_elem_t [NrMemPorts-1:0] mem_idx_word;
  logic       [NrMemPorts-1:0] mem_idx_word_ok;

  // Calculate the memory address for each memory port
  addr_offset_t [NrMemPorts-1:0] mem_req_addr_offset;
  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_mem_req_addr
    logic [31:0] addr;
    logic [31:0] stride;
    logic [31:0] vrf_byte_index;
    logic [31:0] intra_element_offset;
    logic [31:0] offset;
    logic [31:0] mem_base_addr;

    logic [idx_width(N_FU*ELENB)-1:0] word_index;

    // Calculate shift amount for address normalization
    logic [$bits(vew_e)-1:0] log2_num_el_maxew;
    logic [$bits(vew_e)  :0] log2_num_idx_maxew_bytes;
    logic [2 * MAXEW     :0] num_idx_maxew_bytes;

    // Global byte position of this port's next index inside the index vector
    logic [$bits(vlen_t)-1:0] idx_gbyte;

    assign log2_num_el_maxew = MAXEW - mem_spatz_req.vtype.vsew;                       // log2 of the number of SEW elements packed in one MAXEW-wide element
    assign log2_num_idx_maxew_bytes = log2_num_el_maxew + mem_spatz_req.op_mem.ew;
    assign num_idx_maxew_bytes = 1'b1 << log2_num_idx_maxew_bytes;                     // number of index bytes corresponding to one MAXEW-wide element

    assign idx_gbyte = (vlen_t'(port) << log2_num_idx_maxew_bytes)
                     + (mem_idx_counter_q[port] & (num_idx_maxew_bytes - 1))
                     + (((mem_idx_counter_q[port] >> log2_num_idx_maxew_bytes) << log2_num_idx_maxew_bytes) * NrMemPorts);

    // Needed word of the index vector for this port
    assign mem_idx_word[port]    = vreg_elem_t'(idx_gbyte >> $clog2(N_FU*ELENB));
    assign mem_idx_word_ok[port] = (mem_idx_word[port] == vs2_elem_id_q);

    always_comb begin
      word_index = '0;
      addr = '0;
      stride ='0;
      offset ='0;

      // Calculate the raw byte index in the VRF
      if (mem_use_port0_burst && (port == 0)) begin
        // In burst mode port 0 counts the WHOLE transfer, so its address walks
        // linearly. The interleaved form below spreads a per-port counter across the
        // lanes; applying it here would scale the offset by NrMemPorts and every burst
        // after the first would address the wrong words.
        vrf_byte_index = active_mem_counter[port];
      end else begin
        // Default Spatz multi-port parallel calculation
        vrf_byte_index = ({active_mem_counter[port][$bits(vlen_t)-1:MAXEW] << $clog2(NrMemPorts), active_mem_counter[port][int'(MAXEW)-1:0]} + (port << MAXEW));
      end
      // Extract the intra-element offset
      intra_element_offset = vrf_byte_index & ((1 << mem_spatz_req.vtype.vsew) - 1);

      mem_base_addr = mem_spatz_req.rs1;

      // Determine the byte stride between elements
      if (mem_is_strided) begin
        // Strided elements are separated by the stride in rs2
        stride = $signed(mem_spatz_req.rs2);
      end else begin
        // Plain unit-stride
        stride = 32'd1 << mem_spatz_req.vtype.vsew;
      end

      if (mem_is_indexed) begin
        // offset within the currently fetched word
        word_index = idx_gbyte[idx_width(N_FU*ELENB)-1:0];
        unique case (mem_spatz_req.op_mem.ew)
          EW_8 : offset   = vrf_rdata_i[1][8 * word_index +: 8];
          EW_16: offset   = vrf_rdata_i[1][8 * word_index +: 16];
          default: offset = vrf_rdata_i[1][8 * word_index +: 32];
        endcase
        offset += intra_element_offset;
      end else begin
        // Right-shift by vsew to get the element index, then multiply by the byte stride
        offset = $signed(vrf_byte_index >> mem_spatz_req.vtype.vsew) * $signed(stride) + $signed(intra_element_offset);
      end

      addr                      = mem_base_addr + offset;
      mem_req_addr[port]        = (addr >> MAXEW) << MAXEW;
      mem_req_addr_offset[port] = addr[int'(MAXEW)-1:0];
    end
  end: gen_mem_req_addr

  logic v0_t_is_ready;
  // Reuse vrf_read[1] for V0 reading
  assign v0_t_is_ready   = (state_q == VLSU_ReadingV0_t) && (&vrf_rvalid_i);

  // v0 should be read from vrf
  logic [VLEN-1:0]  operand_v0_t,operand_v0_t_q;
  assign operand_v0_t = (state_q == VLSU_ReadingV0_t)? {vrf_rdata_i[1],vrf_rdata_i[0]}:'0;

  // Backup v0.t
  `FFL(operand_v0_t_q, operand_v0_t, v0_t_is_ready, '0)


  // Calculate the register file address
  always_comb begin : gen_vreg_addr
    vd_vreg_addr  = (commit_insn_q.vd << $clog2(NrWordsPerVector)) + $unsigned(vd_elem_id);
    vs2_vreg_addr = (mem_spatz_req.vs2 << $clog2(NrWordsPerVector)) + $unsigned(vs2_elem_id_q);

    v0_t_vreg_addr_lo = vrf_addr_t'(0);   // v0 word 0
    v0_t_vreg_addr_hi = vrf_addr_t'(1);   // v0 word 1
  end

  ///////////////
  //  Control  //
  ///////////////

  // Are we busy?
  logic busy_q, busy_d;
  `FF(busy_q, busy_d, 1'b0)

  // A store is architecturally complete only after all of its writes are
  // acknowledged. The count is global to the ordered VLSU commit queue, so
  // waiting for zero also covers requests from younger queued stores.
  logic commit_insn_complete;
  assign commit_insn_complete = commit_insn_valid && &commit_finished_q &&
                                mem_insn_finished_q[commit_insn_q.id] &&
                                (commit_insn_q.is_load || stores_drained);

  always_comb begin: control_proc
    // Maintain state
    busy_d = busy_q;

    // Do not pop anything
    commit_insn_pop = 1'b0;

    // Do not ack anything
    vlsu_finished_req = 1'b0;

    // Finished the execution!
    if (commit_insn_complete) begin
      commit_insn_pop = 1'b1;
      busy_d          = 1'b0;

      // Acknowledge response when the last load commits to the VRF, or when the store finishes
      vlsu_finished_req = 1'b1;
    end
    // Do we have a new instruction?
    else if (commit_insn_valid && !busy_d)
      busy_d = 1'b1;
  end: control_proc

  // Is the VRF operation valid and are we at the last one?
  logic [N_FU-1:0] commit_operation_valid;
  logic [N_FU-1:0] commit_operation_last;

  // Is instruction a load?
  logic mem_is_load;
  assign mem_is_load = mem_spatz_req.op_mem.is_load;

  // Signal when we are finished with with accessing the memory (necessary
  // for the case with more than one memory port)
  assign spatz_mem_finished_o     = commit_insn_complete;
  assign spatz_mem_str_finished_o = commit_insn_complete && !commit_insn_q.is_load;

  // Do we start at the very fist element
  logic mem_is_vstart_zero;
  assign mem_is_vstart_zero = mem_spatz_req.vstart == 'd0;

  // Is the memory address unaligned
  logic mem_is_addr_unaligned;
  assign mem_is_addr_unaligned = mem_spatz_req.rs1[int'(MAXEW)-1:0] != '0;

  // Do we have to access every single element on its own
  logic mem_is_single_element_operation;
  assign mem_is_single_element_operation = mem_is_addr_unaligned || mem_is_strided || mem_is_indexed || !mem_is_vstart_zero;

  // How large is a single element (in bytes)
  logic [3:0] mem_single_element_size;
  assign mem_single_element_size = 1'b1 << mem_spatz_req.vtype.vsew;

  // How large is an index element (in bytes)
  logic [3:0] mem_idx_single_element_size;
  assign mem_idx_single_element_size = 1'b1 << mem_spatz_req.op_mem.ew;

  // Number of bytes in the index vector for an indexed memory operation
  vlen_t mem_idx_vl;
  assign mem_idx_vl = (mem_spatz_req.vl >> mem_spatz_req.vtype.vsew) << mem_spatz_req.op_mem.ew;

  // Is the memory address unaligned
  logic commit_is_addr_unaligned;
  assign commit_is_addr_unaligned = commit_insn_q.rs1[int'(MAXEW)-1:0] != '0;

  // Do we have to access every single element on its own
  logic commit_is_single_element_operation;
  assign commit_is_single_element_operation = commit_is_addr_unaligned || commit_insn_q.is_strided || commit_insn_q.is_indexed || (commit_insn_q.vstart != '0);

  // Size of an element in the VRF
  logic [3:0] commit_single_element_size;
  assign commit_single_element_size = 1'b1 << commit_insn_q.vsew;

  ////////////////////
  //  Offset Queue  //
  ////////////////////

  // Store the offsets of all loads, for realigning
  // Burst request state. One request on port 0 covers the whole transfer; every lane
  // still reserves its share of the reorder-buffer ids, so all buffers advance together
  // and a single base id describes the burst.
  logic  [NrMemPorts-1:0]                    burst_mode_req;
  logic  [NrMemPorts-1:0]                    burst_use;
  logic  [NrMemPorts-1:0]                    burst_addr_aligned;
  logic  [NrMemPorts-1:0][BurstLenWidth-1:0] burst_len_issue;
  logic  [NrMemPorts-1:0]                    burst_alloc_q, burst_alloc_d;
  logic  [NrMemPorts-1:0][BurstLenWidth-1:0] burst_len_q, burst_len_d;
  logic  [NrMemPorts-1:0][BurstLenWidth-1:0] burst_alloc_cnt_q, burst_alloc_cnt_d;
  id_t   [NrMemPorts-1:0]                    burst_base_id_q, burst_base_id_d;
  logic  [NrMemPorts-1:0]                    burst_send;
  logic  [NrMemPorts-1:0]                    burst_alloc_fire;
  logic  [BurstLenWidth-1:0]                 burst_total_q, burst_total_d;
  vlen_t [NrMemPorts-1:0]                    mem_max_elements;
  vlen_t [NrMemPorts-1:0]                    mem_remaining_bytes;
  vlen_t [NrMemPorts-1:0]                    mem_remaining_words;

  logic exec_is_load;
  assign exec_is_load = (state_q == VLSU_RunningLoad);

  // Non-burst alignment padding. Only port 0 issues a burst, so the adapter gets ONE
  // base id and derives every beat as base+beat. That is valid only while all lanes sit
  // at the same buffer position, so any operation that advances the lanes unequally --
  // a vl that is not a whole multiple of NrMemPorts words, an indexed or strided access,
  // a store -- must pad the short lanes with dummy ids until they catch up.
  logic [NrMemPorts-1:0][idx_width(ELENB+1)-1:0] pad_init;
  logic [NrMemPorts-1:0][idx_width(ELENB+1)-1:0] pad_bytes_q, pad_bytes_d;
  logic [idx_width(ELENB+1)-1:0]                 pad_step;
  logic [NrMemPorts-1:0]                         pad_fire;

  // Round a lane's byte share up to whole words: a partial word is still one request.
  function automatic vlen_t round_up_word(vlen_t bytes);
    return ((bytes + vlen_t'(MemDataWidthB - 1)) >> $clog2(MemDataWidthB)) << $clog2(MemDataWidthB);
  endfunction

  // The shortfall is counted down in the units the lanes fell behind in: a
  // single-element operation moves one element per request, everything else a word.
  assign pad_step = mem_is_single_element_operation
                  ? (idx_width(ELENB+1))'(mem_single_element_size)
                  : (idx_width(ELENB+1))'(ELENB);
  always_comb begin
    pad_bytes_d = pad_bytes_q;
    for (int port = 0; port < NrMemPorts; port++) begin
      // Reload at the instruction boundary, where mem_max_elements is the new op's.
      if (mem_counter_load[port])
        pad_bytes_d[port] = pad_init[port];
      else if (pad_fire[port])
        pad_bytes_d[port] = (pad_bytes_q[port] > pad_step) ? (pad_bytes_q[port] - pad_step)
                                                           : '0;
    end
  end
  `FF(pad_bytes_q, pad_bytes_d, '{default: '0})

  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_burst_state
    `FF(burst_alloc_q[port],     burst_alloc_d[port],     1'b0)
    `FF(burst_len_q[port],       burst_len_d[port],       '0  )
    `FF(burst_alloc_cnt_q[port], burst_alloc_cnt_d[port], '0  )
    `FF(burst_base_id_q[port],   burst_base_id_d[port],   '0  )
  end : gen_burst_state
  `FF(burst_total_q, burst_total_d, '0)

  addr_offset_t [NrMemPorts-1:0] vreg_addr_offset;
  logic [NrMemPorts-1:0] offset_queue_full;
  logic [NrMemPorts-1:0] offset_queue_empty;
  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_offset_queue
    fifo_v3 #(
      .DATA_WIDTH(int'(MAXEW)       ),
      .DEPTH     (NrOutstandingLoads)
    ) i_offset_queue (
      .clk_i     (clk_i                                                                ),
      .rst_ni    (rst_ni                                                               ),
      .flush_i   (1'b0                                                                 ),
      .testmode_i(1'b0                                                                 ),
      .empty_o   (offset_queue_empty[port]                                             ),
      .full_o    (offset_queue_full[port]                                              ),
      // A burst is one request answered by many beats, so per-request offset tracking
      // does not apply to it. Its addressing is linear and aligned, and the datapath
      // derives each beat's offset directly.
      .push_i    (spatz_mem_req_valid[port] && spatz_mem_req_ready[port] && mem_is_load &&
                  !mem_use_port0_burst && !burst_use[port]                             ),
      .data_i    (mem_req_addr_offset[port]                                            ),
      .data_o    (vreg_addr_offset[port]                                               ),
      // ...so its beats must not pop it either.
      .pop_i     (rob_pop[port] && commit_insn_q.is_load &&
                  state_q == VLSU_RunningLoad && !offset_queue_empty[port]              ),
      .usage_o   (/* Unused */                                                         )
    );
  end: gen_offset_queue

  ///////////////////////
  //  Output Register  //
  ///////////////////////

  typedef struct packed {
    vrf_addr_t waddr;
    vrf_data_t wdata;
    vrf_be_t wbe;

    vlsu_rsp_t rsp;
    logic rsp_valid;
  } vrf_req_t;

  vrf_req_t vrf_req_d, vrf_req_q;
  logic     vrf_req_valid_d, vrf_req_ready_d;
  logic     vrf_req_valid_q, vrf_req_ready_q;

  spill_register #(
    .T(vrf_req_t)
  ) i_vrf_req_register (
    .clk_i  (clk_i          ),
    .rst_ni (rst_ni         ),
    .data_i (vrf_req_d      ),
    .valid_i(vrf_req_valid_d),
    .ready_o(vrf_req_ready_d),
    .data_o (vrf_req_q      ),
    .valid_o(vrf_req_valid_q),
    .ready_i(vrf_req_ready_q)
  );

  /////////////////////////
  //  Coalescing Buffer  //
  /////////////////////////

  // Coalesce the data write to VRF after it construct a full vector word
  vrf_req_t coalesce_d, coalesce_q;
  logic     coalesce_valid_d, coalesce_valid_q;

  `FF(coalesce_q, coalesce_d, '0)
  `FF(coalesce_valid_q, coalesce_valid_d, '0)

  // The coalescing buffer is ready to commit when the accumulated byte-enable
  // covers the full VRF word, or when this is the last write of the instruction.
  // Force a commit when the next pending write targets a different VRF word address.
  logic next_addr_different;
  assign next_addr_different = coalesce_valid_q && vrf_req_valid_q &&
                               (coalesce_q.waddr != vrf_req_q.waddr);

  logic coalesce_commit;
  assign coalesce_commit = coalesce_valid_q && (&coalesce_q.wbe || coalesce_q.rsp_valid || next_addr_different);

  // Drive VRF outputs from the coalescing buffer, not the raw spill-register.
  assign vrf_waddr_o = coalesce_q.waddr;
  assign vrf_wdata_o = coalesce_q.wdata;
  assign vrf_wbe_o   = coalesce_q.wbe;
  assign vrf_we_o    = coalesce_commit;
  assign vrf_id_o    = {coalesce_q.rsp.id, mem_spatz_req.id, commit_insn_q.id};

  // The spill register may be popped when the coalescing buffer can accept:
  //   - buffer is empty, OR
  //   - buffer is still accumulating (not yet commit-ready), OR
  //   - buffer is committing this cycle (VRF accepting, freeing a slot)
  assign vrf_req_ready_q = !coalesce_valid_q || !coalesce_commit || vrf_wvalid_i;

  // Ack when the vector store finishes, or when the load's coalesced write commits to the VRF
  assign vlsu_rsp_o       = coalesce_q.rsp_valid && coalesce_commit ? coalesce_q.rsp : '{id: commit_insn_q.id, default: '0};
  assign vlsu_rsp_valid_o = coalesce_q.rsp_valid && coalesce_commit ? vrf_wvalid_i : vlsu_finished_req && ( (commit_insn_q.is_load && commit_insn_q.vl == '0) || (!commit_insn_q.is_load && commit_insn_q.vl != '0) );

  always_comb begin : coalesce_proc
    coalesce_d       = coalesce_q;
    coalesce_valid_d = coalesce_valid_q;

    // When the VRF accepts the coalesced write, clear the buffer.
    if (coalesce_commit && vrf_wvalid_i) begin
      coalesce_d       = '0;
      coalesce_valid_d = 1'b0;
    end

    // Accept a new partial write from the spill-register output.
    if (vrf_req_valid_q && vrf_req_ready_q) begin
      if (coalesce_valid_q && !(coalesce_commit && vrf_wvalid_i)) begin
        // Merge into the existing accumulation (same VRF word in progress):
        // OR the byte enables and splice in only the newly-valid data bytes.
        for (int unsigned i = 0; i < N_FU*ELENB; i++)
          if (vrf_req_q.wbe[i])
            coalesce_d.wdata[8*i +: 8] = vrf_req_q.wdata[8*i +: 8];
        coalesce_d.wbe = coalesce_d.wbe | vrf_req_q.wbe;
        // Carry the rsp metadata from the last write of the instruction.
        if (vrf_req_q.rsp_valid) begin
          coalesce_d.rsp       = vrf_req_q.rsp;
          coalesce_d.rsp_valid = 1'b1;
        end
      end else begin
        // Buffer was empty or just committed — start a fresh accumulation.
        coalesce_d.waddr     = vrf_req_q.waddr;
        coalesce_d.wdata     = vrf_req_q.wdata;
        coalesce_d.wbe       = vrf_req_q.wbe;
        coalesce_d.rsp       = vrf_req_q.rsp;
        coalesce_d.rsp_valid = vrf_req_q.rsp_valid;
        coalesce_valid_d     = 1'b1;
      end
    end
  end : coalesce_proc

`ifndef TARGET_SYNTHESIS
`ifdef TRACE
  // pragma translate_off
  int trace_vrf_wb_fd;
  int trace_mem_fd;
  string trace_vrf_wb_file;
  string trace_mem_file;

  initial begin
    trace_vrf_wb_fd = 0;
    trace_mem_fd = 0;
  end

  always @(posedge clk_i) begin
    if (rst_ni && !$isunknown(hart_id_i) && trace_vrf_wb_fd == 0 && trace_mem_fd == 0) begin
      trace_vrf_wb_file = $sformatf("spatz_vlsu_vrf_wb_hart%0d.log", hart_id_i);
      trace_vrf_wb_fd = $fopen(trace_vrf_wb_file, "w");

      trace_mem_file = $sformatf("spatz_vlsu_mem_trace_hart%0d.log", hart_id_i);
      trace_mem_fd = $fopen(trace_mem_file, "w");
    end
  end

  always_ff @(posedge clk_i) begin
    if (rst_ni && trace_vrf_wb_fd != 0) begin
      if (vrf_we_o && vrf_wvalid_i) begin
        $fdisplay(trace_vrf_wb_fd,
                  "[spatz_vlsu] vrf_wb id_rsp=%0d id_mem=%0d id_commit=%0d waddr=0x%0h wbe=0x%0h wdata=0x%0h vlsu_rsp_valid=%0d id=%0d intf_id=%0d exc=%0d",
                  vrf_id_o[2], vrf_id_o[1], vrf_id_o[0], vrf_waddr_o, vrf_wbe_o, vrf_wdata_o,
                  vlsu_rsp_valid_o, vlsu_rsp_o.id, vlsu_rsp_o.intf_id, vlsu_rsp_o.exc);
      end
    end
  end

  always_ff @(posedge clk_i) begin
    if (rst_ni && trace_mem_fd != 0) begin
      for (int unsigned port = 0; port < NrMemPorts; port++) begin
        automatic int unsigned intf = port / N_FU;
        automatic int unsigned fu   = port % N_FU;
        if (spatz_mem_req_valid_o[port] && spatz_mem_req_ready_i[port]) begin
          if (spatz_mem_req_o[port].write) begin
            $fdisplay(trace_mem_fd,
                      "[spatz_vlsu] mem_req port=%0d intf=%0d fu=%0d id=%0d write=1 addr=0x%0h data=0x%0h",
                      port, intf, fu, mem_req_id[port], spatz_mem_req_o[port].addr, spatz_mem_req_o[port].data);
          end else begin
            $fdisplay(trace_mem_fd,
                      "[spatz_vlsu] mem_req port=%0d intf=%0d fu=%0d id=%0d write=0 addr=0x%0h",
                      port, intf, fu, mem_req_id[port], spatz_mem_req_o[port].addr);
          end
        end

`ifdef MEMPOOL_SPATZ
        if (spatz_mem_rsp_valid_i[port]) begin
          $fdisplay(trace_mem_fd,
                    "[spatz_vlsu] mem_rsp port=%0d write=%0d data=0x%0h",
                    port, spatz_mem_rsp_i[port].write, spatz_mem_rsp_i[port].data);
        end
`else
        if (spatz_mem_rsp_valid_i[port]) begin
          $fdisplay(trace_mem_fd,
                    "[spatz_vlsu] mem_rsp port=%0d data=0x%0h",
                    port, spatz_mem_rsp_i[port].data);
        end
`endif
      end
    end
  end
  // pragma translate_on
`endif
`endif

  //////////////
  // Counters //
  //////////////

  // Signal when a new instruction starts in the VRF/commit stage
  assign commit_insn_start = commit_insn_valid && !busy_q;

  // Do we need to catch up to reach element idx parity? (Because of non-zero vstart)
  vlen_t vreg_start_0;
  assign vreg_start_0 = vlen_t'(commit_insn_q.vstart[$clog2(ELENB)-1:0]);
  logic [N_FU-1:0] catchup;
  for (genvar i = 0; i < N_FU; i++) begin: gen_catchup
    assign catchup[i] = (active_commit_counter[i] < vreg_start_0) & (commit_counter_max[i] != active_commit_counter[i]);
  end: gen_catchup

  for (genvar fu = 0; fu < N_FU; fu++) begin: gen_vreg_counter_proc
    // The total amount of elements we have to work through
    vlen_t max_elements;

    always_comb begin

      // Default value
      max_elements = (commit_insn_q.vl >> $clog2(N_FU*ELENB)) << $clog2(ELENB);
      commit_counter_en[fu] = commit_operation_valid[fu] && (commit_insn_q.is_load && vrf_req_valid_d && vrf_req_ready_d) || (!commit_insn_q.is_load && vrf_rvalid_i[0] && vrf_re_o[0] && (!mem_is_indexed || vrf_rvalid_i[1]));

      // Full transfer
      if (commit_insn_q.vl[$clog2(ELENB) +: $clog2(N_FU)] > fu)
        max_elements += ELENB;
      else if (commit_insn_q.vl[$clog2(N_FU*ELENB)-1:$clog2(ELENB)] == fu)
        max_elements += commit_insn_q.vl[$clog2(ELENB)-1:0];

      // reset commit counter for the next instruction
      commit_counter_load[fu] = commit_insn_start;
      commit_counter_d[fu]    = (commit_insn_q.vstart >> $clog2(N_FU*ELENB)) << $clog2(ELENB);
      if (commit_insn_q.vstart[$clog2(N_FU*ELENB)-1:$clog2(ELENB)] > fu)
        commit_counter_d[fu] += ELENB;
      else if (commit_insn_q.vstart[idx_width(N_FU*ELENB)-1:$clog2(ELENB)] == fu)
        commit_counter_d[fu] += commit_insn_q.vstart[$clog2(ELENB)-1:0];
      commit_operation_valid[fu] = (state_q == VLSU_RunningLoad || state_q == VLSU_RunningStore) && commit_insn_valid && !commit_insn_start && (active_commit_counter[fu] != max_elements) && (catchup[fu] || (!catchup[fu] && ~|catchup));
      commit_operation_last[fu]  = commit_operation_valid[fu] && ((max_elements - active_commit_counter[fu]) <= (commit_is_single_element_operation ? commit_single_element_size : ELENB));
      commit_counter_delta[fu]   = !commit_operation_valid[fu] ? vlen_t'('d0) : commit_is_single_element_operation ? vlen_t'(commit_single_element_size) : commit_operation_last[fu] ? (max_elements - active_commit_counter[fu]) : vlen_t'(ELENB);
      commit_counter_max[fu]     = max_elements;
    end
  end

  assign vd_elem_id = active_commit_counter[N_FU-1] >> $clog2(ELENB);


  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_mem_counter_proc
    // The total amount of elements we have to work through
    vlen_t max_elements, max_idx_elements;

    always_comb begin
      mem_counter_en[port] = spatz_mem_req_ready[port] && spatz_mem_req_valid[port];

      if (mem_use_port0_burst) begin
        // In burst mode port 0 owns the whole transfer and the other ports own none of
        // it: the beats are distributed on the way back, not on the way out, so only
        // port 0 counts requests.
        max_elements = (port == 0) ? mem_spatz_req.vl : '0;
      end else if (NrMemPorts == 1) begin
        max_elements = mem_spatz_req.vl;
      end else begin
        // Default value
        max_elements = (mem_spatz_req.vl >> $clog2(NrMemPorts*MemDataWidthB)) << $clog2(MemDataWidthB);

        if (mem_spatz_req.vl[$clog2(MemDataWidthB) +: $clog2(NrMemPorts)] > port)
          max_elements += MemDataWidthB;
        else if (mem_spatz_req.vl[$clog2(MemDataWidthB) +: $clog2(NrMemPorts)] == port)
          max_elements += mem_spatz_req.vl[$clog2(MemDataWidthB)-1:0];
      end
      mem_max_elements[port]    = max_elements;
      // In burst mode the lanes are deliberately unequal (port 0 owns everything) and
      // the burst's own dummies keep the buffers level, so nothing is owed here.
      // A word operation owes whole requests, so both shares are rounded up to words
      // first; a single-element operation already moves one element per request.
      pad_init[port] = mem_use_port0_burst
                     ? '0
                     : mem_is_single_element_operation
                     ? (idx_width(ELENB+1))'(mem_max_elements[0] - mem_max_elements[port])
                     : (idx_width(ELENB+1))'(round_up_word(mem_max_elements[0]) -
                                             round_up_word(mem_max_elements[port]));

      // How much of this port's share is still outstanding, in bytes and in whole words.
      mem_remaining_bytes[port] = max_elements - active_mem_counter[port];
      mem_remaining_words[port] = mem_remaining_bytes[port] >> $clog2(MemDataWidthB);

      // A burst carries as many words as remain, capped at the configured maximum. A
      // tail is simply a shorter burst; there is no separate tail phase.
      burst_len_calc[port] = (mem_remaining_words[port] >= MaxBurstWords)
                           ? BurstLenWidth'(MaxBurstWords)
                           : BurstLenWidth'(mem_remaining_words[port]);

      // The expander walks consecutive addresses from the request's base, so the base
      // must be aligned to the burst's own span.
      if (BurstAlignBits > MAXEW)
        burst_addr_aligned[port] = (mem_req_addr[port][BurstAlignBits-1:MAXEW] == '0);
      else
        burst_addr_aligned[port] = 1'b1;

      burst_mode_req[port] = mem_is_load && !mem_is_single_element_operation &&
                             mem_use_port0_burst && burst_addr_aligned[port] &&
                             (burst_len_calc[port] > 1) && (port == 0);
      burst_use[port]      = burst_mode_req[port];
      // While allocating, the request length is the burst that was reserved for.
      burst_len_issue[port] = burst_alloc_q[port] ? burst_total_q : burst_len_calc[port];

      mem_operation_valid[port] = mem_spatz_req_valid && !mem_insn_start && (max_elements != active_mem_counter[port]);
      mem_operation_last[port]  = mem_operation_valid[port] &&
                                  ((max_elements - active_mem_counter[port]) <=
                                   (mem_is_single_element_operation ? mem_single_element_size :
                                    (burst_use[port] ? (burst_len_issue[port] * MemDataWidthB)
                                                     : MemDataWidthB)));
      // reset mem counter for the next instruction
      mem_counter_load[port]    = mem_insn_start;
      mem_counter_d[port]       = (mem_spatz_req.vstart >> $clog2(NrMemPorts*MemDataWidthB)) << $clog2(MemDataWidthB);
      if (NrMemPorts == 1)
        mem_counter_d[port] = mem_spatz_req.vstart;
      else
        if (mem_spatz_req.vstart[$clog2(MemDataWidthB) +: $clog2(NrMemPorts)] > port)
          mem_counter_d[port] += MemDataWidthB;
        else if (mem_spatz_req.vstart[$clog2(MemDataWidthB) +: $clog2(NrMemPorts)] == port)
          mem_counter_d[port] += mem_spatz_req.vstart[$clog2(MemDataWidthB)-1:0];

      mem_counter_delta[port] = !mem_operation_valid[port] ? 'd0 :
                                mem_is_single_element_operation ? mem_single_element_size :
                                mem_operation_last[port] ? (max_elements - active_mem_counter[port]) :
                                burst_use[port] ? (burst_len_issue[port] * MemDataWidthB) :
                                MemDataWidthB;
      mem_idx_counter_delta[port] = !mem_operation_valid[port] ? 'd0 : mem_idx_single_element_size;

      mem_counter_max[port] = max_elements;

      // Index counter

      // The following logic is intended to decide if indices need to be fetched from the VRF
      // The logic is as follows:
      // We calculate how many indices are expected to be fetched from the VRF for this port
      // This signal gives more flexibility in index fetching especially if SEW and index width are different

      // E.g. vl=2 SEW=16 index_width=32 and 32b config
      // port 0 is the only port sending memory requests
      // But index needs to be fetched corresponding to 2 ports - port 0 and port 1
      // This signal is used to decide if we need to fetch next index or not

      max_idx_elements = (max_elements >> mem_spatz_req.vtype.vsew) << mem_spatz_req.op_mem.ew;
      mem_idx_vrf_fetch_pending[port] = mem_spatz_req_valid && !mem_insn_start && (max_idx_elements != mem_idx_counter_q[port]);
      mem_idx_counter_d[port]     = mem_counter_d[port];
    end
  end

  ///////////
  // State //
  ///////////

  logic vlsu_rsp_valid_q; // register the instruction finish signal
  logic v0_t_is_ready_q;
  logic v0_t_read_done;
  `FFLARNC(v0_t_read_done,1'b1,v0_t_is_ready,vlsu_rsp_valid_o,1'b0,clk_i,rst_ni);
  `FF(v0_t_is_ready_q,v0_t_is_ready,'0);

  always_comb begin: p_state
    // Maintain state
    state_d = state_q;
    write_pending = 1'b0;

    for (int port = 0; port < NrMemPorts; port++) begin
      write_pending |= (spatz_mem_req_o[port].write & spatz_mem_req_valid_o[port]);
    end

    unique case (state_q)
      VLSU_RunningLoad: begin
        if(commit_insn_valid && !commit_insn_q.vm && !v0_t_read_done)
          state_d = VLSU_ReadingV0_t;
        if (commit_insn_valid && !commit_insn_q.is_load)
          if (&rob_empty)
            state_d = VLSU_RunningStore;
      end

      VLSU_ReadingV0_t:
        if(v0_t_is_ready & ~v0_t_is_ready_q) begin
          state_d = VLSU_RunningLoad;
          if (commit_insn_valid && !commit_insn_q.is_load)
            state_d = VLSU_RunningStore;
        end
        else state_d = state_q;

      VLSU_RunningStore: begin
        if(commit_insn_valid && !commit_insn_q.vm && !v0_t_read_done)
          state_d = VLSU_ReadingV0_t;
        if (commit_insn_valid && commit_insn_q.is_load)
          if (&rob_empty)
            if (!write_pending)
              state_d = VLSU_RunningLoad;
      end

      default:;
    endcase
  end: p_state

  //////////////////////////
  // Memory/VRF Interface //
  //////////////////////////

  // Memory request signals
  id_t  [NrMemPorts-1:0]                   mem_req_id;
  logic [NrMemPorts-1:0][MemDataWidth-1:0] mem_req_data;
  logic [NrMemPorts-1:0]                   mem_req_svalid;
  logic [NrMemPorts-1:0][ELEN/8-1:0]       mem_req_strb;
  logic [NrMemPorts-1:0]                   mem_req_lvalid;
  logic [NrMemPorts-1:0]                   mem_req_last;

  // Number of pending requests
  logic [NrMemPorts-1:0][idx_width(NrOutstandingLoads):0] mem_pending_d, mem_pending_q;
  logic [NrMemPorts-1:0] mem_pending;
  `FF(mem_pending_q, mem_pending_d, '{default: '0})
  always_comb begin
    // Maintain state
    mem_pending_d = mem_pending_q;

    for (int port = 0; port < NrMemPorts; port++) begin
      mem_pending[port] = mem_pending_q[port] != '0;

      // New request sent. A burst is ONE request on port 0 that returns beats to every
      // buffer, so it owes each lane its share -- not the whole length to port 0, which
      // would leave the other lanes reading "owes nothing" and dropping their beats.
      // The charge keys on the REQUEST, not the mode: a one-word request issued while in
      // burst mode owes a share only where that word lands.
      if (mem_use_port0_burst) begin
        if (mem_is_load && spatz_mem_req_valid[0] && spatz_mem_req_ready[0] && mem_req_lvalid[0])
          mem_pending_d[port] = mem_pending_d[port] +
                                burst_port_share(spatz_mem_req[0].burst_len, port);
      end else if (mem_is_load && spatz_mem_req_valid[port] && spatz_mem_req_ready[port]) begin
        mem_pending_d[port] = mem_pending_d[port] + spatz_mem_req[port].burst_len;
      end

      // Response used. RunningLoad-gated so the store-leftover drain (which
      // can fire in the load branch while still in RunningStore) never
      // decrements a counter that only tracks load responses (underflow).
      // A dummy was never charged -- the charge counts a request's real beats -- so
      // letting its drain decrement here would break one-charge-one-decrement and the
      // counter would read zero with beats still owed.
      if (commit_insn_q.is_load && state_q == VLSU_RunningLoad && rob_rvalid[port] &&
          rob_pop[port] && !rob_dummy[port] && (mem_pending_q[port] != '0))
        mem_pending_d[port]--;
    end
  end

`ifndef SYNTHESIS
`ifdef MEMPOOL_SPATZ
  // ROB balance: a load response with nothing outstanding on the port is
  // spurious (mem_pending counts issued-minus-consumed requests, so an
  // in-flight response still counts as pending). A response writing into a
  // *full* ROB is legal -- full_o asserts at NumWords-1 and the response
  // targets its own allocated slot -- so do not assert on it.
  for (genvar port = 0; port < NrMemPorts; port++) begin: gen_rsp_spurious_assertions
    always_ff @(posedge clk_i) begin
      if (rst_ni) begin
        assert (!(spatz_mem_rsp_valid_i[port] && !spatz_mem_rsp_i[port].write &&
                  mem_pending_q[port] == '0))
          else $error("Spatz VLSU load response with no request outstanding");
      end
    end
  end: gen_rsp_spurious_assertions
`endif
`endif

  // Generate masking based on v0.t
  logic [VLEN-1:0] vm_masking;

  always_comb begin
    vm_masking = '1;
    if(!commit_insn_q.vm) begin
      case (commit_insn_q.vsew)
        // i < (VLEN/vsew)*8 where 8 --> max lmul
        EW_8:for(int i=0;i<VLEN;i=i+1)begin
          vm_masking[i*1+:1] = {1{operand_v0_t_q[i]}};
        end
        EW_16:for(int i=0;i<(VLEN/2);i=i+1)begin
          vm_masking[i*2+:2] = {2{operand_v0_t_q[i]}};
        end
        EW_32: for(int i=0;i<(VLEN/4);i=i+1)begin
          vm_masking[i*4+:4] = {4{operand_v0_t_q[i]}};
        end
        default: if (MAXEW == EW_64) for(int i=0;i<(VLEN/8);i=i+1)begin
          vm_masking[i*8+:8] = {8{operand_v0_t_q[i]}};
        end
      endcase
    end
  end

  vlen_t [NrMemPorts-1:0] mem_slice_base;
  vlen_t [NrMemPorts-1:0] commit_slice_base;

  always_comb begin
    for (int unsigned port = 0; port < NrMemPorts; port++) begin
      mem_slice_base[port] = (active_mem_counter[port] >> $clog2(ELENB)) * VRFWordBWidth;
      commit_slice_base[port] = (active_commit_counter[port] >> $clog2(ELENB)) * VRFWordBWidth;
    end
  end


  // Intermediate wbe, before vm_masking.
  vrf_be_t load_wbe;

  // Monitor the vm_wbe selected from vm_masking
  vrf_be_t vm_wbe;

  // Select 8-bit masking for each port, before reordering according to rs1
  logic [NrMemPorts-1:0][ELEN/8-1:0] vm_wbe_store;

  // Intermediate strb, before vm_masking.
  logic [NrMemPorts-1:0][ELEN/8-1:0] store_strb;

  // To monitor the vm_masking on each port.
  logic [NrMemPorts-1:0][ELEN/8-1:0] vm_strb;

  always_comb begin
    for (int port = 0; port < NrMemPorts; port++) begin
      vm_wbe_store[port] = commit_insn_q.vm ? {ELENB{1'b1}} : vm_masking[mem_slice_base[port] + port*ELENB +: ELENB];
    end
  end

  // verilator lint_off LATCH
  always_comb begin
    load_wbe = '0;

    vrf_raddr_o     = (state_q == VLSU_ReadingV0_t)? {v0_t_vreg_addr_hi, v0_t_vreg_addr_lo}:{vs2_vreg_addr, vd_vreg_addr};
    vrf_re_o        = '0;
    vrf_req_d       = '0;
    vrf_req_valid_d = 1'b0;

    rob_wdata = '0;
    rob_wid   = '0;
    rob_push  = '0;
    rob_pop   = '0;
    rob_req_id = '0;
    rob_req_dummy = '0;
    pad_fire      = '0;

    mem_req_id     = '0;
    mem_req_data   = '0;
    mem_req_strb   = '0;
    mem_req_svalid = '0;
    mem_req_lvalid = '0;
    mem_req_last   = '0;

    // Propagate request ID
    vrf_req_d.rsp.id    = commit_insn_q.id;

    vrf_req_d.rsp_valid = commit_insn_valid && &commit_finished_d && mem_insn_finished_d[commit_insn_q.id];

    // Request indexes
    vrf_re_o[1] = (state_q == VLSU_ReadingV0_t)? 1'b1:mem_is_indexed; // for indexed load/store we need to read vs2
    if (state_q == VLSU_ReadingV0_t)
      vrf_re_o[0] = 1'b1;

    vs2_elem_id_d = vs2_elem_id_q;

    // Advance to the next index word only when no port that still has indices to consume needs the current one
    if (mem_is_indexed && |mem_idx_vrf_fetch_pending && !(|(mem_idx_vrf_fetch_pending & mem_idx_word_ok)))
      vs2_elem_id_d = vs2_elem_id_q + 1;
    if (mem_spatz_req_ready)
      vs2_elem_id_d = '0;

    // Select load vs store ROB handling by the committing instruction, but
    // when the commit queue is momentarily empty (a bubble) fall back to the
    // authoritative VLSU state. Otherwise a bubble sends us into the store
    // else-branch, whose drain pops the mem-side's outstanding (not-yet-valid)
    // load entries (empty_read) while the load-response push below is skipped,
    // dropping responses. State only flips on &rob_empty, so during
    // RunningLoad the ROB is exclusively loads.
    if (commit_insn_valid ? commit_insn_q.is_load : (state_q == VLSU_RunningLoad)) begin
      // If we have a valid element in the buffer, put it back to the register file
      if (state_q == VLSU_RunningLoad && |commit_operation_valid) begin
        // Enable write back to the VRF if we have a valid element in all buffers that still have to write something back.
        vrf_req_d.waddr = vd_vreg_addr;
        // rob_rvalid: data is in the rob ready to be written back to VRF.
        // Gate on the commit-side element counters, NOT on mem_pending:
        // mem_pending counts *issued* requests, so a port whose last beats are
        // still stuck behind NoC backpressure reads 0 and used to be treated
        // as "owes no data". The writeback then fired early with garbage in
        // that port's lanes, commit_counter advanced without a matching ROB
        // pop, and the load committed while responses were in flight.
        // commit_finished_q is the authoritative per-FU "delivered its quota".
        vrf_req_valid_d = &(rob_dvalid | commit_finished_q) && !(&commit_finished_q) && (commit_insn_q.vm || v0_t_read_done);
        for (int unsigned port = 0; port < NrMemPorts; port++) begin
          automatic logic [63:0] data = rob_rdata[port];

          // Shift data to correct position if we have an unaligned memory request
          if (MAXEW == EW_32)
            unique case ((commit_insn_q.is_strided || commit_insn_q.is_indexed) ? vreg_addr_offset[port] : commit_insn_q.rs1[1:0])
              2'b01: data   = {data[7:0], data[31:8]};
              2'b10: data   = {data[15:0], data[31:16]};
              2'b11: data   = {data[23:0], data[31:24]};
              default: data = data;
            endcase
          else
            unique case ((commit_insn_q.is_strided || commit_insn_q.is_indexed) ? vreg_addr_offset[port] : commit_insn_q.rs1[2:0])
              3'b001: data  = {data[7:0], data[63:8]};
              3'b010: data  = {data[15:0], data[63:16]};
              3'b011: data  = {data[23:0], data[63:24]};
              3'b100: data  = {data[31:0], data[63:32]};
              3'b101: data  = {data[39:0], data[63:40]};
              3'b110: data  = {data[47:0], data[63:48]};
              3'b111: data  = {data[55:0], data[63:56]};
              default: data = data;
            endcase

          // Pop stored element and free space in buffer
          rob_pop[port] = rob_dvalid[port] && vrf_req_valid_d && vrf_req_ready_d && commit_counter_en[port];

          // Shift data to correct position if we have a strided memory access
          if (commit_insn_q.is_strided || commit_insn_q.is_indexed)
            if (MAXEW == EW_32)
              unique case (active_commit_counter[port][1:0])
                2'b01: data   = {data[23:0], data[31:24]};
                2'b10: data   = {data[15:0], data[31:16]};
                2'b11: data   = {data[7:0], data[31:8]};
                default: data = data;
              endcase
            else
              unique case (active_commit_counter[port][2:0])
                3'b001: data  = {data[55:0], data[63:56]};
                3'b010: data  = {data[47:0], data[63:48]};
                3'b011: data  = {data[39:0], data[63:40]};
                3'b100: data  = {data[31:0], data[63:32]};
                3'b101: data  = {data[23:0], data[63:24]};
                3'b110: data  = {data[15:0], data[63:16]};
                3'b111: data  = {data[7:0], data[63:8]};
                default: data = data;
              endcase

          vrf_req_d.wdata[ELEN*port +: ELEN] = data;

          // Create write byte enable mask for register file
          if (commit_counter_en[port])
            if (commit_is_single_element_operation) begin
              automatic logic [$clog2(ELENB)-1:0] shift = active_commit_counter[port][$clog2(ELENB)-1:0];
              automatic logic [ELENB-1:0] mask          = '1;
              case (commit_insn_q.vsew)
                EW_8 : mask   = 1;
                EW_16: mask   = 3;
                EW_32: mask   = 15;
                default: mask = '1;
              endcase

              load_wbe[ELENB*port +: ELENB] = (mask << shift);

              vm_wbe = vm_masking[commit_slice_base[port] +: VRFWordBWidth];
              vrf_req_d.wbe = load_wbe & vm_wbe;
            end
            else begin
              for (int unsigned k = 0; k < ELENB; k++) begin
                load_wbe[ELENB*port+k] = (k < commit_counter_delta[port]);
                vrf_req_d.wbe = load_wbe & (commit_insn_q.vm ? {VRFWordBWidth{1'b1}} : vm_masking[commit_slice_base[port] +: VRFWordBWidth]);
              end
            end
        end
      end

      for (int unsigned port = 0; port < NrMemPorts; port++) begin
        // Write the load result to the buffer
        rob_wdata[port] = spatz_mem_rsp_i[port].data;
`ifdef MEMPOOL_SPATZ
        rob_wid[port]   = spatz_mem_rsp_i[port].id;
        // Need to consider out-of-order memory response. The response write
        // flag (round-tripped through the request id) classifies load data vs
        // store acknowledgements exactly; only load data enters the ROB.
        rob_push[port]  = spatz_mem_rsp_valid_i[port] && (state_q == VLSU_RunningLoad || state_q == VLSU_ReadingV0_t) && spatz_mem_rsp_i[port].write == '0;
`else
        rob_push[port]  = spatz_mem_rsp_valid_i[port] && (state_q == VLSU_RunningLoad || state_q == VLSU_ReadingV0_t) && store_count_q[port] == '0;
`endif
        // A store pushes VRF data to every port's ROB, and only the store
        // branch drains ports with no beats left. If the store commits and
        // the head flips to this load before that drain finishes, the
        // leftovers strand here (rob never empties, the Store->Load switch
        // never fires). While still in RunningStore every ROB entry is store
        // data (load issue is RunningLoad-gated below), so draining is safe.
        if (state_q == VLSU_RunningStore && !rob_empty[port])
          rob_pop[port] = 1'b1;
        // A dummy left at the head by an earlier operation (a pad, a remainder or a final
        // burst row) is discarded here; the commit above consumes only real beats.
        if (rob_dhead[port])
          rob_pop[port] = 1'b1;
        // A lane that has issued everything it owes still takes dummy ids until it has
        // allocated as many as lane 0, so the buffers stay level for the next burst.
        if (!mem_use_port0_burst && !mem_operation_valid[port] &&
            (pad_bytes_q[port] != '0) && !rob_full[port] && rob_id_valid[port] &&
            !rob_req_block[port]) begin
          pad_fire[port]      = 1'b1;
          rob_req_id[port]    = 1'b1;
          rob_req_dummy[port] = 1'b1;
        end

        // A remainder too short to burst stays on the word path, and that request
        // advances ONLY lane 0. The other lanes must still take an id, or the buffers
        // drift apart and the single base id the next burst derives from stops being
        // valid. Port 0 is evaluated first in this loop, so its intent is settled here.
        if (mem_use_port0_burst && (port != 0) && mem_req_lvalid[0] && !burst_send[0] &&
            spatz_mem_req_ready[0]) begin
          rob_req_id[port]    = 1'b1;
          rob_req_dummy[port] = 1'b1;
        end

        // Reserve this lane's ids for the burst. The walk runs while nothing is being
        // issued, so it is outside the request arms below.
        if (burst_alloc_fire[port] && !rob_req_block[port])
          rob_req_id[port] = 1'b1;
        // The final id of a lane the last row does not reach carries no beat. Marking it
        // a dummy keeps every lane's count at burst_rows(), which is what makes the one
        // base id valid; it drains without reaching the register file.
        if (burst_alloc_fire[port] &&
            (burst_alloc_cnt_q[port] == (burst_len_q[port] - BurstLenWidth'(1))) &&
            (burst_port_share(burst_len_calc[0], port) < burst_len_q[port]))
          rob_req_dummy[port] = 1'b1;

        if (burst_use[port] && mem_operation_valid[port]) begin
          // One request for the whole burst, addressed from the lane's base id. The
          // memory expands it and returns each beat under its own id, so the response
          // path needs no burst case.
          if (burst_send[port]) begin
            mem_req_lvalid[port] = (!mem_is_indexed || (vrf_rvalid_i[1] && mem_idx_word_ok[port])) && mem_spatz_req.op_mem.is_load && (state_q == VLSU_RunningLoad);
            mem_req_id[port]     = burst_base_id_q[port];
            mem_req_last[port]   = mem_operation_last[port];
          end
        end else if (!rob_full[port] && !offset_queue_full[port] && mem_operation_valid[port]) begin
          rob_req_id[port]     = spatz_mem_req_ready[port] & spatz_mem_req_valid[port];

          // If we have an index oepration, we ensure we are not fetching the next index
          // This is because fetch_next_idx uses mem_idx_counter_q signal and requires a 1 cycle bubble before issuing the next index operation
          // This could be optimized but index operations are anyways slow and not performance critical
          // Only issue load requests in RunningLoad: a response arriving
          // while the FSM still sits in RunningStore (Store->Load switch
          // window) cannot be pushed (rob_push is state-gated) and would leak
          // its ROB allocation forever.
          mem_req_lvalid[port] = (!mem_is_indexed || (vrf_rvalid_i[1] && mem_idx_word_ok[port])) && mem_spatz_req.op_mem.is_load && (state_q == VLSU_RunningLoad);
          mem_req_id[port]     = rob_id[port];
          mem_req_last[port]   = mem_operation_last[port];
        end
      end
    // Store operation
    end else begin
      // Read new element from the register file and store it to the buffer
      if (state_q == VLSU_RunningStore && !(|rob_full) && |commit_operation_valid) begin
        vrf_re_o[0] = 1'b1;

        for (int unsigned port = 0; port < NrMemPorts; port++) begin
          rob_wdata[port]  = vrf_rdata_i[0][ELEN*port +: ELEN];
          rob_wid[port]    = rob_id[port];
          rob_req_id[port] = vrf_rvalid_i[0] && (!mem_is_indexed || vrf_rvalid_i[1]);
          rob_push[port]   = rob_req_id[port];
        end
      end

      for (int unsigned port = 0; port < NrMemPorts; port++) begin
        vm_strb[port] = vm_wbe_store[port];

        // Read element from buffer and execute memory request
        // A dummy head is not store data: discard it before issuing.
        if (mem_operation_valid[port] && !rob_dhead[port]) begin
          automatic logic [63:0] data = rob_rdata[port];

          // Shift data to lsb if we have a strided or indexed memory access
          if (mem_is_strided || mem_is_indexed)
            if (MAXEW == EW_32)
              unique case (active_mem_counter[port][1:0])
                2'b01: begin
                  data          = {data[7:0], data[31:8]};
                  vm_strb[port] = {vm_wbe_store[port][0],   vm_wbe_store[port][3:1]};
                end
                2'b10: begin
                  data          = {data[15:0], data[31:16]};
                  vm_strb[port] = {vm_wbe_store[port][1:0], vm_wbe_store[port][3:2]};
                end
                2'b11: begin
                  data          = {data[23:0], data[31:24]};
                  vm_strb[port] = {vm_wbe_store[port][2:0], vm_wbe_store[port][3]};
                end
                default: vm_strb[port] = vm_wbe_store[port];
              endcase
            else
              // Shift vm_masking along with data
              unique case (active_mem_counter[port][2:0])
                3'b001: begin
                  data = {data[7:0], data[63:8]};
                  vm_strb[port] = {vm_wbe_store[port][0],vm_wbe_store[port][7:1]};
                end
                3'b010: begin
                  data = {data[15:0], data[63:16]};
                  vm_strb[port] = {vm_wbe_store[port][1:0],vm_wbe_store[port][7:2]};
                end
                3'b011: begin
                  data = {data[23:0], data[63:24]};
                  vm_strb[port] = {vm_wbe_store[port][2:0],vm_wbe_store[port][7:3]};
                end
                3'b100: begin
                  data = {data[31:0], data[63:32]};
                  vm_strb[port] = {vm_wbe_store[port][3:0],vm_wbe_store[port][7:4]};
                end
                3'b101: begin
                  data = {data[39:0], data[63:40]};
                  vm_strb[port] = {vm_wbe_store[port][4:0],vm_wbe_store[port][7:5]};
                end
                3'b110: begin
                  data = {data[47:0], data[63:48]};
                  vm_strb[port] = {vm_wbe_store[port][5:0],vm_wbe_store[port][7:6]};
                end
                3'b111: begin
                  data = {data[55:0], data[63:56]};
                  vm_strb[port] = {vm_wbe_store[port][6:0],vm_wbe_store[port][7]};
                end
                default: vm_strb[port] = vm_wbe_store[port]; // Do nothing
              endcase

          // Shift data to correct position if we have an unaligned memory request
          if (MAXEW == EW_32)
              unique case ((mem_is_strided || mem_is_indexed) ? mem_req_addr_offset[port] : mem_spatz_req.rs1[1:0])
                2'b01: begin
                  mem_req_data[port] = {data[23:0], data[31:24]};
                  vm_strb[port]      = {vm_strb[port][2:0], vm_strb[port][3]};
                end
                2'b10: begin
                  mem_req_data[port] = {data[15:0], data[31:16]};
                  vm_strb[port]      = {vm_strb[port][1:0], vm_strb[port][3:2]};
                end
                2'b11: begin
                  mem_req_data[port] = {data[7:0], data[31:8]};
                  vm_strb[port]      = {vm_strb[port][0], vm_strb[port][3:1]};
                end
                default: mem_req_data[port] = data;
              endcase
          else
            unique case ((mem_is_strided || mem_is_indexed) ? mem_req_addr_offset[port] : mem_spatz_req.rs1[2:0])
              3'b001: begin
                // Reoreder vm_masking along with data
                mem_req_data[port]  = {data[55:0], data[63:56]};
                vm_strb[port] = {vm_strb[port][6:0],vm_strb[port][7]};
              end
              3'b010: begin
                mem_req_data[port]  = {data[47:0], data[63:48]};
                vm_strb[port] = {vm_strb[port][5:0],vm_strb[port][7:6]};
              end
              3'b011: begin
                mem_req_data[port]  = {data[39:0], data[63:40]};
                vm_strb[port] = {vm_strb[port][4:0],vm_strb[port][7:5]};
              end
              3'b100: begin
                mem_req_data[port]  = {data[31:0], data[63:32]};
                vm_strb[port] = {vm_strb[port][3:0],vm_strb[port][7:4]};
              end
              3'b101: begin
                mem_req_data[port]  = {data[23:0], data[63:24]};
                vm_strb[port] = {vm_strb[port][2:0],vm_strb[port][7:3]};
              end
              3'b110: begin
                mem_req_data[port]  = {data[15:0], data[63:16]};
                vm_strb[port] = {vm_strb[port][1:0],vm_strb[port][7:2]};
              end
              3'b111: begin
                mem_req_data[port]  = {data[7:0], data[63:8]};
                vm_strb[port] = {vm_strb[port][0],vm_strb[port][7:1]};
              end
              default: begin
                mem_req_data[port] = data;
                vm_strb[port] = vm_strb[port];
              end
            endcase

          mem_req_svalid[port] = rob_rvalid[port] && (!mem_is_indexed || (vrf_rvalid_i[1] && mem_idx_word_ok[port])) && !mem_spatz_req.op_mem.is_load && (commit_insn_q.vm || v0_t_read_done);
          mem_req_id[port]     = rob_rid[port];
          mem_req_last[port]   = mem_operation_last[port];
          rob_pop[port]        = spatz_mem_req_valid[port] && spatz_mem_req_ready[port];

          // Create byte enable signal for memory request
          if (mem_is_single_element_operation) begin
            automatic logic [$clog2(ELENB)-1:0] shift = (mem_is_strided || mem_is_indexed) ? mem_req_addr_offset[port] : active_mem_counter[port][$clog2(ELENB)-1:0] + commit_insn_q.rs1[int'(MAXEW)-1:0];
            automatic logic [MemDataWidthB-1:0] mask  = '1;
            case (mem_spatz_req.vtype.vsew)
              EW_8 : mask   = 1;
              EW_16: mask   = 3;
              EW_32: mask   = 15;
              default: mask = '1;
            endcase

            store_strb[port] = mask << shift;

            mem_req_strb[port] = store_strb[port] & vm_strb[port];
          end
          else begin
            for (int unsigned k = 0; k < ELENB; k++) begin
              store_strb[port][k] = k < mem_counter_delta[port];
            end
            mem_req_strb[port] = store_strb[port] & (commit_insn_q.vm ? {ELENB{1'b1}} : vm_masking[mem_slice_base[port] + port*ELENB +: ELENB]);
          end
        end else begin
          // Clear empty buffer id requests, and a dummy head (see above)
          if (!rob_empty[port])
            rob_pop[port] = 1'b1;
        end
      end
    end
  end
  // verilator lint_on LATCH

  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_rob_req_block
    // A full window only. A tail consumes the window unevenly, so it falls back to the
    // walk instead of reserving a block it cannot fill.
    assign rob_blk_req[port] = (BlockWords > 1) &&
                               burst_alloc_q[port] && !burst_reserved_q &&
                               (burst_alloc_cnt_q[port] == '0) &&
                               (burst_total_q == BurstLenWidth'(MaxBurstWords));
    // The buffers are driven by the ALL-PORTS decision, not by their own request. A
    // buffer commits its pointer on its own id_req_block_i && room_block_o, so a lane
    // asserting its own request while another lacked room would advance alone and
    // diverge from the reduction below.
    assign rob_req_block[port] = burst_block_fire;
  end : gen_rob_req_block

  always_comb begin : proc_burst_block_fire
    burst_block_fire = (BlockWords > 1);
    for (int port = 0; port < NrMemPorts; port++)
      burst_block_fire &= rob_blk_req[port] && rob_room_block[port];
  end : proc_burst_block_fire

  // One flop per core, and none at all when the feature is off.
  if (BlockWords > 1) begin : gen_burst_reserved
    `FF(burst_reserved_q, burst_reserved_d, 1'b0)
  end else begin : gen_no_burst_reserved
    assign burst_reserved_q = 1'b0;
  end

  // Every lane has reserved its whole share, so the one burst request may go out.
  logic burst_alloc_ready;
  always_comb begin : proc_burst_alloc_ready
    burst_alloc_ready = 1'b1;
    for (int port = 0; port < NrMemPorts; port++)
      // A lane whose share is zero is legitimately ready: a burst shorter than
      // NrMemPorts words has no beat for the high lanes, and demanding a non-zero share
      // from every port would deadlock every tail of 2..NrMemPorts-1 words.
      burst_alloc_ready &= burst_alloc_q[port] &&
                           (burst_alloc_cnt_q[port] == burst_len_q[port]);
    // ...but the burst must still carry something.
    burst_alloc_ready &= (burst_total_q != '0);
  end : proc_burst_alloc_ready

  always_comb begin : proc_burst_alloc
    burst_alloc_d     = burst_alloc_q;
    burst_len_d       = burst_len_q;
    burst_alloc_cnt_d = burst_alloc_cnt_q;
    burst_base_id_d   = burst_base_id_q;
    burst_total_d     = burst_total_q;
    burst_reserved_d  = burst_reserved_q;
    burst_send        = '0;
    burst_alloc_fire  = '0;

    for (int port = 0; port < NrMemPorts; port++) begin
      if (!exec_is_load) begin
        // The burst machinery is load-only; clear any stale state before stores.
        burst_alloc_d[port]     = 1'b0;
        burst_len_d[port]       = '0;
        burst_alloc_cnt_d[port] = '0;
        burst_base_id_d[port]   = '0;
        if ((BlockWords > 1) && (port == 0)) burst_reserved_d = 1'b0;
      end else begin
        // Start an allocation when port 0 becomes eligible. The decision is port 0's --
        // it is the only port that issues -- but EVERY port allocates, because every
        // reorder buffer receives a share of the beats.
        if (!burst_alloc_q[port] && mem_operation_valid[0] && burst_use[0]) begin
          burst_alloc_d[port]     = 1'b1;
          // This lane's own share, so all buffers advance by the same number of ids.
          burst_len_d[port]       = burst_rows(burst_len_calc[0]);
          burst_alloc_cnt_d[port] = '0;
          burst_total_d           = burst_len_calc[0];
        end else if (burst_block_fire) begin
          // One cycle for the whole window: base and count land together, so the request
          // reaches its handshake in decide -> reserve -> send rather than walking an id
          // per cycle. The trailing ids this burst does not reach were marked dummies by
          // the buffer itself, so the lanes stay level.
          burst_base_id_d[port]   = rob_id[port];
          burst_alloc_cnt_d[port] = burst_len_q[port];
          if (port == 0) burst_reserved_d = 1'b1;
        end else if (burst_alloc_q[port] && (burst_alloc_cnt_q[port] < burst_len_q[port])) begin
          // The walk, used whenever the window was not taken.
          if (!rob_full[port] && !offset_queue_full[port]) begin
            burst_alloc_fire[port] = 1'b1;
            if (burst_alloc_cnt_q[port] == '0)
              burst_base_id_d[port] = rob_id[port];
            burst_alloc_cnt_d[port] = burst_alloc_cnt_q[port] + 1'b1;
          end
        end

        // One request covers every port's share, so it may only leave once every buffer
        // holds its ids -- otherwise beats would arrive for a port with nowhere to put them.
        burst_send[port] = burst_alloc_ready;

        // Clear EVERY port's state on the one handshake. It exists only on port 0, so
        // gating each port on its own would leave the others latched as allocated: they
        // would never reserve for the next burst and port 0 would run ahead, diverging
        // the allocators that the single base id depends on.
        if (burst_send[0] && mem_req_lvalid[0] && spatz_mem_req_ready[0]) begin
          burst_alloc_d[port]     = 1'b0;
          burst_len_d[port]       = '0;
          burst_alloc_cnt_d[port] = '0;
          burst_total_d           = '0;
          if ((BlockWords > 1) && (port == 0)) burst_reserved_d = 1'b0;
        end
      end
    end
  end : proc_burst_alloc

  // Create memory requests
  for (genvar port = 0; port < NrMemPorts; port++) begin : gen_mem_req
    spill_register #(
      .T(spatz_mem_req_t)
    ) i_spatz_mem_req_register (
      .clk_i   (clk_i                      ),
      .rst_ni  (rst_ni                     ),
      .data_i  (spatz_mem_req[port]        ),
      .valid_i (spatz_mem_req_valid[port]  ),
      .ready_o (spatz_mem_req_ready[port]  ),
      .data_o  (spatz_mem_req_o[port]      ),
      .valid_o (spatz_mem_req_valid_o[port]),
      .ready_i (spatz_mem_req_ready_i[port])
    );
`ifdef MEMPOOL_SPATZ
    // ID is required in Mempool-Spatz
    assign spatz_mem_req[port].id    = mem_req_id[port];
    assign spatz_mem_req[port].addr  = mem_req_addr[port];
    assign spatz_mem_req[port].mode  = '0; // Request always uses user privilege level
    assign spatz_mem_req[port].size  = mem_spatz_req.vtype.vsew[1:0];
    assign spatz_mem_req[port].write = !mem_is_load;
    // One is the single-word request the integration's burst adapter passes through.
    assign spatz_mem_req[port].burst_len = (mem_req_lvalid[port] && burst_send[port])
                                         ? burst_len_issue[port] : BurstLenWidth'(1);
    assign spatz_mem_req[port].strb  = mem_req_strb[port];
    assign spatz_mem_req[port].data  = mem_req_data[port];
    assign spatz_mem_req[port].last  = mem_req_last[port];
    assign spatz_mem_req[port].spec  = 1'b0; // Request is never speculative
    assign spatz_mem_req_valid[port] = mem_req_svalid[port] || mem_req_lvalid[port];
`else
    assign spatz_mem_req[port].addr  = mem_req_addr[port];
    assign spatz_mem_req[port].write = !mem_is_load;
    assign spatz_mem_req[port].amo   = reqrsp_pkg::AMONone;
    assign spatz_mem_req[port].data  = mem_req_data[port];
    assign spatz_mem_req[port].strb  = mem_req_strb[port];
    assign spatz_mem_req[port].user  = '0;
    assign spatz_mem_req_valid[port] = (state_q == VLSU_RunningLoad || state_q == VLSU_RunningStore) && (mem_req_svalid[port] || mem_req_lvalid[port]);
`endif
  end

  ////////////////
  // Assertions //
  ////////////////

  if (MemDataWidth != ELEN)
    $error("[spatz_vlsu] The memory data width needs to be equal to %d.", ELEN);

  if (NumRespPorts != NrMemPorts)
    $error("[spatz_vlsu] NumRespPorts (%0d) must equal NrMemPorts (%0d) until the burst receive path is ported.",
           NumRespPorts, NrMemPorts);

  if (NrMemPorts != N_FU)
    $error("[spatz_vlsu] The number of memory ports needs to be equal to the number of FUs.");

  if (NrMemPorts != 2**$clog2(NrMemPorts))
    $error("[spatz_vlsu] The NrMemPorts parameter needs to be a power of two");

endmodule : spatz_vlsu