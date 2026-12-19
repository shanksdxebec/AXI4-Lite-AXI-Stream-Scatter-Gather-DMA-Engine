`timescale 1ns/1ps

module simple_dma #(
    parameter int ADDR_WIDTH = 16,
    parameter int DATA_WIDTH = 32
) (
    input  logic                    aclk,
    input  logic                    aresetn,

    // AXI4-Lite Control/Status Slave Interface (0x00 - 0x2C)
    input  logic [5:0]              s_axil_awaddr,
    input  logic                    s_axil_awvalid,
    output logic                    s_axil_awready,
    input  logic [31:0]             s_axil_wdata,
    input  logic [3:0]              s_axil_wstrb,
    input  logic                    s_axil_wvalid,
    output logic                    s_axil_wready,
    output logic [1:0]              s_axil_bresp,
    output logic                    s_axil_bvalid,
    input  logic                    s_axil_bready,
    input  logic [5:0]              s_axil_araddr,
    input  logic                    s_axil_arvalid,
    output logic                    s_axil_arready,
    output logic [31:0]             s_axil_rdata,
    output logic [1:0]              s_axil_rresp,
    output logic                    s_axil_rvalid,
    input  logic                    s_axil_rready,

    // Memory Read Master Interface (Shared by SG Fetcher & MM2S, 1-cycle latency)
    output logic                    mem_rd_en,
    output logic [ADDR_WIDTH-1:0]   mem_rd_addr,
    input  logic [DATA_WIDTH-1:0]   mem_rd_data,

    // Memory Write Master Interface (S2MM)
    output logic                    mem_wr_en,
    output logic [ADDR_WIDTH-1:0]   mem_wr_addr,
    output logic [DATA_WIDTH-1:0]   mem_wr_data,

    // AXI-Stream Master Output Interface (MM2S)
    output logic [DATA_WIDTH-1:0]   m_axis_tdata,
    output logic                    m_axis_tvalid,
    input  logic                    m_axis_tready,
    output logic                    m_axis_tlast,

    // AXI-Stream Slave Input Interface (S2MM)
    input  logic [DATA_WIDTH-1:0]   s_axis_tdata,
    input  logic                    s_axis_tvalid,
    output logic                    s_axis_tready,
    input  logic                    s_axis_tlast
);

    // -------------------------------------------------------------------------
    // 1. AXI4-Lite Control/Status Registers
    // -------------------------------------------------------------------------
    logic [ADDR_WIDTH-1:0] reg_src_addr; // 0x08
    logic [15:0]           reg_src_len;  // 0x0C
    logic                  mm2s_busy;
    logic                  mm2s_done;
    logic                  mm2s_start_csr;

    logic [ADDR_WIDTH-1:0] reg_dst_addr; // 0x18
    logic [15:0]           reg_dst_len;  // 0x1C
    logic                  s2mm_busy;
    logic                  s2mm_done;
    logic                  s2mm_err;
    logic                  s2mm_start_csr;

    logic [ADDR_WIDTH-1:0] reg_sg_base;  // 0x28
    logic [15:0]           reg_sg_count; // 0x2C
    logic                  sg_busy;
    logic                  sg_done;
    logic                  sg_err;
    logic                  sg_start_csr;

    // Internal start triggers (either CPU CSR write or SG engine)
    logic                  sg_kick_engines;
    logic [ADDR_WIDTH-1:0] sg_desc_src;
    logic [ADDR_WIDTH-1:0] sg_desc_dst;
    logic [15:0]           sg_desc_len;

    wire mm2s_start = mm2s_start_csr || sg_kick_engines;
    wire s2mm_start = s2mm_start_csr || sg_kick_engines;

    logic aw_seen, w_seen;
    logic [5:0]  aw_addr_lat;
    logic [31:0] w_data_lat;
    logic [3:0]  w_strb_lat;

    assign s_axil_awready = !aw_seen && !s_axil_bvalid;
    assign s_axil_wready  = !w_seen  && !s_axil_bvalid;

    wire aw_fire  = s_axil_awvalid && s_axil_awready;
    wire w_fire   = s_axil_wvalid  && s_axil_wready;
    wire do_write = (aw_seen || aw_fire) && (w_seen || w_fire);

    wire [5:0]  eff_awaddr = aw_seen ? aw_addr_lat : s_axil_awaddr;
    wire [31:0] eff_wdata  = w_seen  ? w_data_lat  : s_axil_wdata;
    wire [3:0]  eff_wstrb  = w_seen  ? w_strb_lat  : s_axil_wstrb;

    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            aw_seen        <= 1'b0;
            aw_addr_lat    <= '0;
            w_seen         <= 1'b0;
            w_data_lat     <= '0;
            w_strb_lat     <= '0;
            s_axil_bvalid  <= 1'b0;
            s_axil_bresp   <= 2'b00;
            reg_src_addr   <= '0;
            reg_src_len    <= '0;
            mm2s_start_csr <= 1'b0;
            reg_dst_addr   <= '0;
            reg_dst_len    <= '0;
            s2mm_start_csr <= 1'b0;
            reg_sg_base    <= '0;
            reg_sg_count   <= '0;
            sg_start_csr   <= 1'b0;
        end else begin
            mm2s_start_csr <= 1'b0;
            s2mm_start_csr <= 1'b0;
            sg_start_csr   <= 1'b0;

            // Mirror active SG descriptor fields into shadow registers for debug visibility
            if (sg_kick_engines) begin
                reg_src_addr <= sg_desc_src;
                reg_src_len  <= sg_desc_len;
                reg_dst_addr <= sg_desc_dst;
                reg_dst_len  <= sg_desc_len;
            end

            if (aw_fire && !do_write) begin
                aw_seen     <= 1'b1;
                aw_addr_lat <= s_axil_awaddr;
            end
            if (w_fire && !do_write) begin
                w_seen     <= 1'b1;
                w_data_lat <= s_axil_wdata;
                w_strb_lat <= s_axil_wstrb;
            end

            if (do_write) begin
                aw_seen       <= 1'b0;
                w_seen        <= 1'b0;
                s_axil_bvalid <= 1'b1;
                s_axil_bresp  <= 2'b00;
                case (eff_awaddr[5:2])
                    4'h0: begin // 0x00: MM2S_CTRL
                        if (eff_wstrb[0] && eff_wdata[0] && !mm2s_busy && !sg_busy && (reg_src_len > 16'd0))
                            mm2s_start_csr <= 1'b1;
                    end
                    4'h2: begin // 0x08: MM2S_SRC
                        for (int b = 0; b < (ADDR_WIDTH + 7) / 8; b++)
                            if (eff_wstrb[b]) reg_src_addr[b*8 +: 8] <= eff_wdata[b*8 +: 8];
                    end
                    4'h3: begin // 0x0C: MM2S_LEN
                        if (eff_wstrb[0]) reg_src_len[7:0]  <= eff_wdata[7:0];
                        if (eff_wstrb[1]) reg_src_len[15:8] <= eff_wdata[15:8];
                    end
                    4'h4: begin // 0x10: S2MM_CTRL
                        if (eff_wstrb[0] && eff_wdata[0] && !s2mm_busy && !sg_busy && (reg_dst_len > 16'd0))
                            s2mm_start_csr <= 1'b1;
                    end
                    4'h6: begin // 0x18: S2MM_DST
                        for (int b = 0; b < (ADDR_WIDTH + 7) / 8; b++)
                            if (eff_wstrb[b]) reg_dst_addr[b*8 +: 8] <= eff_wdata[b*8 +: 8];
                    end
                    4'h7: begin // 0x1C: S2MM_LEN
                        if (eff_wstrb[0]) reg_dst_len[7:0]  <= eff_wdata[7:0];
                        if (eff_wstrb[1]) reg_dst_len[15:8] <= eff_wdata[15:8];
                    end
                    4'h8: begin // 0x20: SG_CTRL
                        if (eff_wstrb[0] && eff_wdata[0] && !sg_busy && !mm2s_busy && !s2mm_busy && (reg_sg_count > 16'd0))
                            sg_start_csr <= 1'b1;
                    end
                    4'hA: begin // 0x28: SG_BASE
                        for (int b = 0; b < (ADDR_WIDTH + 7) / 8; b++)
                            if (eff_wstrb[b]) reg_sg_base[b*8 +: 8] <= eff_wdata[b*8 +: 8];
                    end
                    4'hB: begin // 0x2C: SG_COUNT
                        if (eff_wstrb[0]) reg_sg_count[7:0]  <= eff_wdata[7:0];
                        if (eff_wstrb[1]) reg_sg_count[15:8] <= eff_wdata[15:8];
                    end
                    default: ;
                endcase
            end else if (s_axil_bvalid && s_axil_bready) begin
                s_axil_bvalid <= 1'b0;
            end
        end
    end

    assign s_axil_arready = !s_axil_rvalid;
    always_ff @(posedge aclk or negedge aresetn) begin
        if (!aresetn) begin
            s_axil_rvalid <= 1'b0;
            s_axil_rdata  <= '0;
            s_axil_rresp  <= 2'b00;
        end else if (s_axil_arvalid && s_axil_arready) begin
            s_axil_rvalid <= 1'b1;
            s_axil_rresp  <= 2'b00;
            case (s_axil_araddr[5:2])
                4'h0:    s_axil_rdata <= '0;
                4'h1:    s_axil_rdata <= {30'h0, mm2s_done, mm2s_busy};
                4'h2:    s_axil_rdata <= {{(32-ADDR_WIDTH){1'b0}}, reg_src_addr};
                4'h3:    s_axil_rdata <= {16'h0, reg_src_len};
                4'h4:    s_axil_rdata <= '0;
                4'h5:    s_axil_rdata <= {29'h0, s2mm_err, s2mm_done, s2mm_busy};
                4'h6:    s_axil_rdata <= {{(32-ADDR_WIDTH){1'b0}}, reg_dst_addr};
                4'h7:    s_axil_rdata <= {16'h0, reg_dst_len};
                4'h8:    s_axil_rdata <= '0;
                4'h9:    s_axil_rdata <= {29'h0, sg_err, sg_done, sg_busy};
                4'hA:    s_axil_rdata <= {{(32-ADDR_WIDTH){1'b0}}, reg_sg_base};
                4'hB:    s_axil_rdata <= {16'h0, reg_sg_count};
                default: s_axil_rdata <= '0;
            endcase
        end else if (s_axil_rvalid && s_axil_rready) begin
            s_axil_rvalid <= 1'b0;
        end
    end

    // -------------------------------------------------------------------------
    // 2. Scatter-Gather Descriptor Fetcher & Sequencer FSM
    // -------------------------------------------------------------------------
  typedef enum logic [2:0] {
    SG_IDLE,
    SG_REQ_W0,
    SG_WAIT_W0,
    SG_CAP_W0,
    SG_WAIT_W1,
    SG_CAP_W1,
    SG_RUN_XFER
  } sg_state_t;
  
  sg_state_t             sg_state;
  logic [ADDR_WIDTH-1:0] sg_ptr;
  logic [15:0]           sg_rem;
  logic                  sg_rd_en;
  logic [ADDR_WIDTH-1:0] sg_rd_addr;
  
  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      sg_state        <= SG_IDLE;
      sg_busy         <= 1'b0;
      sg_done         <= 1'b0;
      sg_err          <= 1'b0;
      sg_ptr          <= '0;
      sg_rem          <= '0;
      sg_rd_en        <= 1'b0;
      sg_rd_addr      <= '0;
      sg_kick_engines <= 1'b0;
      sg_desc_src     <= '0;
      sg_desc_dst     <= '0;
      sg_desc_len     <= '0;
    end else begin
      sg_rd_en        <= 1'b0;
      sg_kick_engines <= 1'b0;
      case (sg_state)
        SG_IDLE: begin
          if (sg_start_csr) begin
            sg_busy  <= 1'b1;
            sg_done  <= 1'b0;
            sg_err   <= 1'b0;
            sg_ptr   <= reg_sg_base;
            sg_rem   <= reg_sg_count;
            sg_state <= SG_REQ_W0;
          end
        end
        SG_REQ_W0: begin
          // Issue Word 0 read: {dst_addr[15:0], src_addr[15:0]}
          sg_rd_en   <= 1'b1;
          sg_rd_addr <= sg_ptr;
          sg_state   <= SG_WAIT_W0;
        end
        SG_WAIT_W0: begin
          // Pipeline Word 1 read while Word 0 is in SRAM
          sg_rd_en   <= 1'b1;
          sg_rd_addr <= sg_ptr + 1'b1;
          sg_state   <= SG_CAP_W0;
        end
        SG_CAP_W0: begin
          // Word 0 arrives on mem_rd_data
          sg_desc_src <= mem_rd_data[ADDR_WIDTH-1:0];
          sg_desc_dst <= mem_rd_data[16 +: ADDR_WIDTH];
          sg_state    <= SG_CAP_W1;
        end
        SG_CAP_W1: begin
          // Word 1 arrives on mem_rd_data: {16'h0, len[15:0]}
          sg_desc_len <= mem_rd_data[15:0];
          if (mem_rd_data[15:0] == 16'd0) begin
            sg_busy  <= 1'b0;
            sg_done  <= 1'b1;
            sg_err   <= 1'b1;
            sg_state <= SG_IDLE;
          end else begin
            sg_kick_engines <= 1'b1;
            sg_state        <= SG_RUN_XFER;
          end
        end
        SG_RUN_XFER: begin
          // Wait until kick pulse has launched engines and both finish
          if (!sg_kick_engines && !mm2s_busy && !s2mm_busy) begin
            if (s2mm_err) begin
              sg_busy  <= 1'b0;
              sg_done  <= 1'b1;
              sg_err   <= 1'b1;
              sg_state <= SG_IDLE;
            end else if (sg_rem == 16'd1) begin
              sg_busy  <= 1'b0;
              sg_done  <= 1'b1;
              sg_rem   <= 16'd0;
              sg_state <= SG_IDLE;
            end else begin
              sg_ptr   <= sg_ptr + 16'd2;
              sg_rem   <= sg_rem - 16'd1;
              sg_state <= SG_REQ_W0;
            end
          end
        end
        default: sg_state <= SG_IDLE;
      endcase
    end
  end
// -------------------------------------------------------------------------
// 3. MM2S Pipelined 1-Beat/Cycle Engine with 2-Entry Skid Buffer
// -------------------------------------------------------------------------
  logic [ADDR_WIDTH-1:0] issue_addr;
  logic [15:0]           issue_rem;
  logic [15:0]           commit_rem;
  logic                  mm2s_rd_en;
  logic [ADDR_WIDTH-1:0] mm2s_rd_addr;
  logic                  rd_last_d1;
  logic                  rd_valid_q;
  logic                  rd_last_q;
  logic [1:0]            skid_count;
  logic [DATA_WIDTH-1:0] skid_data [0:1];
  logic                  skid_last [0:1];
  // Arbitrate SRAM read port (SG fetcher only runs when MM2S is idle)
  assign mem_rd_en   = sg_rd_en ? 1'b1       : mm2s_rd_en;
  assign mem_rd_addr = sg_rd_en ? sg_rd_addr : mm2s_rd_addr;
  wire m_axis_fire    = m_axis_tvalid && m_axis_tready;
  wire out_can_accept = !m_axis_tvalid || m_axis_fire;
  wire can_issue      = mm2s_busy && (issue_rem > 16'd0) && ((commit_rem - issue_rem) < 16'd3);
  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      mm2s_busy     <= 1'b0;
      mm2s_done     <= 1'b0;
      issue_addr    <= '0;
      issue_rem     <= '0;
      commit_rem    <= '0;
      mm2s_rd_en    <= 1'b0;
      mm2s_rd_addr  <= '0;
      rd_last_d1    <= 1'b0;
      rd_valid_q    <= 1'b0;
      rd_last_q     <= 1'b0;
      skid_count    <= 2'd0;
      skid_data[0]  <= '0;
      skid_data[1]  <= '0;
      skid_last[0]  <= 1'b0;
      skid_last[1]  <= 1'b0;
      m_axis_tdata  <= '0;
      m_axis_tvalid <= 1'b0;
      m_axis_tlast  <= 1'b0;
    end else begin
      mm2s_rd_en <= 1'b0;
      rd_last_d1 <= 1'b0;
      if (!mm2s_busy) begin
        if (mm2s_start) begin
          mm2s_busy  <= 1'b1;
          mm2s_done  <= 1'b0;
          issue_addr <= sg_kick_engines ? sg_desc_src : reg_src_addr;
          issue_rem  <= sg_kick_engines ? sg_desc_len : reg_src_len;
          commit_rem <= sg_kick_engines ? sg_desc_len : reg_src_len;
        end
      end else begin
        if (can_issue) begin
          mm2s_rd_en   <= 1'b1;
          mm2s_rd_addr <= issue_addr;
          rd_last_d1   <= (issue_rem == 16'd1);
          issue_addr   <= issue_addr + 1'b1;
          issue_rem    <= issue_rem - 1'b1;
        end
        rd_valid_q <= mm2s_rd_en;
        rd_last_q  <= rd_last_d1;
        if (out_can_accept) begin
          if (skid_count > 2'd0) begin
            m_axis_tdata  <= skid_data[0];
            m_axis_tvalid <= 1'b1;
            m_axis_tlast  <= skid_last[0];
            if (rd_valid_q) begin
              if (skid_count == 2'd2) begin
                skid_data[0] <= skid_data[1];
                skid_last[0] <= skid_last[1];
                skid_data[1] <= mem_rd_data;
                skid_last[1] <= rd_last_q;
                skid_count   <= 2'd2;
              end else begin
                skid_data[0] <= mem_rd_data;
                skid_last[0] <= rd_last_q;
                skid_count   <= 2'd1;
              end
            end else begin
              skid_data[0] <= skid_data[1];
              skid_last[0] <= skid_last[1];
              skid_count   <= skid_count - 2'd1;
            end
          end else if (rd_valid_q) begin
            m_axis_tdata  <= mem_rd_data;
            m_axis_tvalid <= 1'b1;
            m_axis_tlast  <= rd_last_q;
          end else begin
            m_axis_tvalid <= 1'b0;
            m_axis_tlast  <= 1'b0;
          end
        end else if (rd_valid_q) begin
          skid_data[skid_count[0]] <= mem_rd_data;
          skid_last[skid_count[0]] <= rd_last_q;
          skid_count               <= skid_count + 2'd1;
        end
        if (m_axis_fire) begin
          if (commit_rem == 16'd1) begin
            mm2s_busy  <= 1'b0;
            mm2s_done  <= 1'b1;
            commit_rem <= 16'd0;
          end else begin
            commit_rem <= commit_rem - 1'b1;
          end
        end
      end
    end
  end
// -------------------------------------------------------------------------
// 4. S2MM 1-Beat/Cycle Stream-to-Memory Write Engine
// -------------------------------------------------------------------------
  logic [ADDR_WIDTH-1:0] s2mm_addr;
  logic [15:0]           s2mm_rem;
  assign s_axis_tready = s2mm_busy && (s2mm_rem > 16'd0);
  wire s_axis_fire     = s_axis_tvalid && s_axis_tready;
  always_ff @(posedge aclk or negedge aresetn) begin
    if (!aresetn) begin
      s2mm_busy   <= 1'b0;
      s2mm_done   <= 1'b0;
      s2mm_err    <= 1'b0;
      s2mm_addr   <= '0;
      s2mm_rem    <= '0;
      mem_wr_en   <= 1'b0;
      mem_wr_addr <= '0;
      mem_wr_data <= '0;
    end else begin
      mem_wr_en <= 1'b0;
      if (!s2mm_busy) begin
        if (s2mm_start) begin
          s2mm_busy <= 1'b1;
          s2mm_done <= 1'b0;
          s2mm_err  <= 1'b0;
          s2mm_addr <= sg_kick_engines ? sg_desc_dst : reg_dst_addr;
          s2mm_rem  <= sg_kick_engines ? sg_desc_len : reg_dst_len;
        end
      end else if (s_axis_fire) begin
        mem_wr_en   <= 1'b1;
        mem_wr_addr <= s2mm_addr;
        mem_wr_data <= s_axis_tdata;
        s2mm_addr   <= s2mm_addr + 1'b1;
        if (s2mm_rem == 16'd1) begin
          s2mm_busy <= 1'b0;
          s2mm_done <= 1'b1;
          s2mm_rem  <= 16'd0;
          if (!s_axis_tlast)
            s2mm_err <= 1'b1;
        end else begin
          s2mm_rem <= s2mm_rem - 1'b1;
          if (s_axis_tlast)
            s2mm_err <= 1'b1;
        end
      end
    end
  end
// -------------------------------------------------------------------------
// 5. AXI-Stream Protocol & Datapath Integrity Assertions (SVA)
// -------------------------------------------------------------------------
  property p_tvalid_stable;
    @(posedge aclk) disable iff (!aresetn)
    (m_axis_tvalid && !m_axis_tready) |=> m_axis_tvalid;
  endproperty
  assert property (p_tvalid_stable)
    else $error("[DMA_SVA] AXI-Stream violation: m_axis_tvalid dropped before m_axis_tready!");
    property p_tdata_stable;
      @(posedge aclk) disable iff (!aresetn)
      (m_axis_tvalid && !m_axis_tready) |=> $stable(m_axis_tdata);
    endproperty
    assert property (p_tdata_stable)
      else $error("[DMA_SVA] AXI-Stream violation: m_axis_tdata changed during backpressure!");
      property p_tlast_stable;
        @(posedge aclk) disable iff (!aresetn)
        (m_axis_tvalid && !m_axis_tready) |=> $stable(m_axis_tlast);
      endproperty
      assert property (p_tlast_stable)
        else $error("[DMA_SVA] AXI-Stream violation: m_axis_tlast changed during backpressure!");
        property p_tlast_exact;
          @(posedge aclk) disable iff (!aresetn)
          m_axis_tvalid |-> (m_axis_tlast == (commit_rem == 16'd1));
        endproperty
        assert property (p_tlast_exact)
          else $error("[DMA_SVA] TLAST mismatch: tlast=%b when commit_rem=%0d", m_axis_tlast, commit_rem);
          property p_no_x_on_valid;
            @(posedge aclk) disable iff (!aresetn)
            m_axis_tvalid |-> !$isunknown({m_axis_tdata, m_axis_tlast});
          endproperty
          assert property (p_no_x_on_valid)
            else $error("[DMA_SVA] X/Z detected on m_axis_tdata or m_axis_tlast while m_axis_tvalid=1!");
            endmodule
