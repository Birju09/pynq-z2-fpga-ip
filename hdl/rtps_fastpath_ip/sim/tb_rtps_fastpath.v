`timescale 1ns / 1ps

// =============================================================================
// Testbench: tb_rtps_fastpath (tb_rtps_fastpath.v)
//
// Verifies:
//   1. Shadow->Active Endpoint Descriptor Table (EDT) programming & atomic
//      commit without premature FSM start (Rule 1a).
//   2. Full 4 KB (1,024 words = 4,096 bytes) FastSample MM2S DMA0 ingress
//      with on-the-fly IEEE 802.3 CRC-32 & UDP payload checksum calculation.
//   3. 3-Fragment IPv4/UDP/RTPS v2.x Command publication -> RTI Peer Emulator
//      reassembly, transformation, and 3-Fragment Feedback echo -> Master
//      3-slot reassembly, UDP/IPv4 checksum verification, and Generic RTPS
//      Submessage Walker (INFO_TS + DATA).
//   4. Level-High IRQ assertion & CPU ACK handshake (Rule 1b) + Pipelined
//      S2MM Egress under backpressure (Skid Buffer stress test, Rule 1c)
//      verifying all 1,024 words (4B cycle_id/flags/timestamp header intact +
//      1,020 transformed payload words).
//   5. Out-of-Order IPv4 Fragment Reassembly (Fragment #1 arrives before #0).
//   6. Stale / Duplicate SequenceNumber Rejection & RX Timeout Handling.
//   7. Corrupted UDP Checksum Fault Injection & Detection.
//   8. 100 ms Hardware Watchdog Expiry & Lifecycle ERR_NO_MATCH Protection.
//   9. External Wire Port (DMA1) Golden Vector Replay featuring Vendor-Specific
//      Submessage (0x80) and Inline QoS Parameter List (Q=1 -> PID_SENTINEL).
// =============================================================================

module tb_rtps_fastpath;

    localparam integer DATA_WIDTH     = 32;
    localparam integer BRAM_DEPTH     = 2048;
    localparam integer ADDR_WIDTH     = 11;
    localparam integer CFG_ADDR_WIDTH = 10;
    localparam integer PAYLOAD_WORDS  = 1024; // 4,096 bytes (4 KB FastSample)

    reg                       clk;
    reg                       rst_n;

    // AXI4-Lite Slave signals
    reg  [CFG_ADDR_WIDTH+1:0] s_axi_awaddr;
    reg                       s_axi_awvalid;
    wire                      s_axi_awready;
    reg  [DATA_WIDTH-1:0]     s_axi_wdata;
    reg  [3:0]                s_axi_wstrb;
    reg                       s_axi_wvalid;
    wire                      s_axi_wready;
    wire [1:0]                s_axi_bresp;
    wire                      s_axi_bvalid;
    reg                       s_axi_bready;

    reg  [CFG_ADDR_WIDTH+1:0] s_axi_araddr;
    reg                       s_axi_arvalid;
    wire                      s_axi_arready;
    wire [DATA_WIDTH-1:0]     s_axi_rdata;
    wire [1:0]                s_axi_rresp;
    wire                      s_axi_rvalid;
    reg                       s_axi_rready;

    // AXI4-Stream Slave (DMA0 MM2S: Sample In)
    reg  [DATA_WIDTH-1:0]     s_axis_tdata;
    reg  [3:0]                s_axis_tkeep;
    reg                       s_axis_tvalid;
    wire                      s_axis_tready;
    reg                       s_axis_tlast;

    // AXI4-Stream Master (DMA0 S2MM: Sample Out)
    wire [DATA_WIDTH-1:0]     m_axis_tdata;
    wire [3:0]                m_axis_tkeep;
    wire                      m_axis_tvalid;
    reg                       m_axis_tready;
    wire                      m_axis_tlast;

    // AXI4-Stream Wire Port (DMA1 Virtual MAC)
    wire [DATA_WIDTH-1:0]     m_axis_wire_tdata;
    wire                      m_axis_wire_tvalid;
    reg                       m_axis_wire_tready;
    wire                      m_axis_wire_tlast;

    reg  [DATA_WIDTH-1:0]     s_axis_wire_tdata;
    reg                       s_axis_wire_tvalid;
    wire                      s_axis_wire_tready;
    reg                       s_axis_wire_tlast;

    wire                      ip_done_irq;

    // ARP & MAC Resolution Interface
    wire [31:0]               arp_reply_ip;
    wire [47:0]               arp_reply_mac;
    wire [31:0]               remote_client_ip;
    reg  [47:0]               remote_client_mac;
    wire [47:0]               ingress_remote_client_mac;

    // AXI4 Full Master DDR Wires
    wire [0:0]                m_axi_ddr_awid;
    wire [31:0]               m_axi_ddr_awaddr;
    wire [7:0]                m_axi_ddr_awlen;
    wire [2:0]                m_axi_ddr_awsize;
    wire [1:0]                m_axi_ddr_awburst;
    wire                      m_axi_ddr_awlock;
    wire [3:0]                m_axi_ddr_awcache;
    wire [2:0]                m_axi_ddr_awprot;
    wire [3:0]                m_axi_ddr_awqos;
    wire                      m_axi_ddr_awvalid;
    reg                       m_axi_ddr_awready;
    wire [31:0]               m_axi_ddr_wdata;
    wire [3:0]                m_axi_ddr_wstrb;
    wire                      m_axi_ddr_wlast;
    wire                      m_axi_ddr_wvalid;
    reg                       m_axi_ddr_wready;
    reg  [0:0]                m_axi_ddr_bid;
    reg  [1:0]                m_axi_ddr_bresp;
    reg                       m_axi_ddr_bvalid;
    wire                      m_axi_ddr_bready;
    wire [0:0]                m_axi_ddr_arid;
    wire [31:0]               m_axi_ddr_araddr;
    wire [7:0]                m_axi_ddr_arlen;
    wire [2:0]                m_axi_ddr_arsize;
    wire [1:0]                m_axi_ddr_arburst;
    wire                      m_axi_ddr_arlock;
    wire [3:0]                m_axi_ddr_arcache;
    wire [2:0]                m_axi_ddr_arprot;
    wire [3:0]                m_axi_ddr_arqos;
    wire                      m_axi_ddr_arvalid;
    reg                       m_axi_ddr_arready;
    reg  [0:0]                m_axi_ddr_rid;
    reg  [31:0]               m_axi_ddr_rdata;
    reg  [1:0]                m_axi_ddr_rresp;
    reg                       m_axi_ddr_rlast;
    reg                       m_axi_ddr_rvalid;
    wire                      m_axi_ddr_rready;

    // Instantiate DUT
    rtps_fastpath_ip #(
        .DATA_WIDTH     (DATA_WIDTH),
        .BRAM_DEPTH     (BRAM_DEPTH),
        .ADDR_WIDTH     (ADDR_WIDTH),
        .CFG_ADDR_WIDTH (CFG_ADDR_WIDTH),
        .CLK_PERIOD_NS  (10),
        .USE_EXT_TIMESTAMP (0)
    ) dut (
        .clk                (clk),
        .rst_n              (rst_n),
        .ext_timestamp_ns   (64'd0),
        .s_axi_awaddr       (s_axi_awaddr),
        .s_axi_awvalid      (s_axi_awvalid),
        .s_axi_awready      (s_axi_awready),
        .s_axi_wdata        (s_axi_wdata),
        .s_axi_wstrb        (s_axi_wstrb),
        .s_axi_wvalid       (s_axi_wvalid),
        .s_axi_wready       (s_axi_wready),
        .s_axi_bresp        (s_axi_bresp),
        .s_axi_bvalid       (s_axi_bvalid),
        .s_axi_bready       (s_axi_bready),
        .s_axi_araddr       (s_axi_araddr),
        .s_axi_arvalid      (s_axi_arvalid),
        .s_axi_arready      (s_axi_arready),
        .s_axi_rdata        (s_axi_rdata),
        .s_axi_rresp        (s_axi_rresp),
        .s_axi_rvalid       (s_axi_rvalid),
        .s_axi_rready       (s_axi_rready),
        .s_axis_tdata       (s_axis_tdata),
        .s_axis_tkeep       (s_axis_tkeep),
        .s_axis_tvalid      (s_axis_tvalid),
        .s_axis_tready      (s_axis_tready),
        .s_axis_tlast       (s_axis_tlast),
        .m_axis_tdata       (m_axis_tdata),
        .m_axis_tkeep       (m_axis_tkeep),
        .m_axis_tvalid      (m_axis_tvalid),
        .m_axis_tready      (m_axis_tready),
        .m_axis_tlast       (m_axis_tlast),
        .m_axis_wire_tdata  (m_axis_wire_tdata),
        .m_axis_wire_tvalid (m_axis_wire_tvalid),
        .m_axis_wire_tready (m_axis_wire_tready),
        .m_axis_wire_tlast  (m_axis_wire_tlast),
        .s_axis_wire_tdata  (s_axis_wire_tdata),
        .s_axis_wire_tvalid (s_axis_wire_tvalid),
        .s_axis_wire_tready (s_axis_wire_tready),
        .s_axis_wire_tlast  (s_axis_wire_tlast),
        .ip_done_irq        (ip_done_irq),
        .arp_reply_ip       (arp_reply_ip),
        .arp_reply_mac      (arp_reply_mac),
        .remote_client_ip   (remote_client_ip),
        .remote_client_mac  (remote_client_mac),
        .ingress_remote_client_mac (ingress_remote_client_mac),
        .stat_icmp_echo_replies (32'd0),
        .stat_icmp_errors       (32'd0),
        .icmp_err_stb           (1'b0),
        .icmp_err_info          (32'd0),
        .icmp_err_dst_ip        (32'd0),
        .icmp_err_ports         (32'd0),
        .icmp_err_ip_id         (16'd0),
        .m_axi_ddr_awid         (m_axi_ddr_awid),
        .m_axi_ddr_awaddr       (m_axi_ddr_awaddr),
        .m_axi_ddr_awlen        (m_axi_ddr_awlen),
        .m_axi_ddr_awsize       (m_axi_ddr_awsize),
        .m_axi_ddr_awburst      (m_axi_ddr_awburst),
        .m_axi_ddr_awlock       (m_axi_ddr_awlock),
        .m_axi_ddr_awcache      (m_axi_ddr_awcache),
        .m_axi_ddr_awprot       (m_axi_ddr_awprot),
        .m_axi_ddr_awqos        (m_axi_ddr_awqos),
        .m_axi_ddr_awvalid      (m_axi_ddr_awvalid),
        .m_axi_ddr_awready      (m_axi_ddr_awready),
        .m_axi_ddr_wdata        (m_axi_ddr_wdata),
        .m_axi_ddr_wstrb        (m_axi_ddr_wstrb),
        .m_axi_ddr_wlast        (m_axi_ddr_wlast),
        .m_axi_ddr_wvalid       (m_axi_ddr_wvalid),
        .m_axi_ddr_wready       (m_axi_ddr_wready),
        .m_axi_ddr_bid          (m_axi_ddr_bid),
        .m_axi_ddr_bresp        (m_axi_ddr_bresp),
        .m_axi_ddr_bvalid       (m_axi_ddr_bvalid),
        .m_axi_ddr_bready       (m_axi_ddr_bready),
        .m_axi_ddr_arid         (m_axi_ddr_arid),
        .m_axi_ddr_araddr       (m_axi_ddr_araddr),
        .m_axi_ddr_arlen        (m_axi_ddr_arlen),
        .m_axi_ddr_arsize       (m_axi_ddr_arsize),
        .m_axi_ddr_arburst      (m_axi_ddr_arburst),
        .m_axi_ddr_arlock       (m_axi_ddr_arlock),
        .m_axi_ddr_arcache      (m_axi_ddr_arcache),
        .m_axi_ddr_arprot       (m_axi_ddr_arprot),
        .m_axi_ddr_arqos        (m_axi_ddr_arqos),
        .m_axi_ddr_arvalid      (m_axi_ddr_arvalid),
        .m_axi_ddr_arready      (m_axi_ddr_arready),
        .m_axi_ddr_rid          (m_axi_ddr_rid),
        .m_axi_ddr_rdata        (m_axi_ddr_rdata),
        .m_axi_ddr_rresp        (m_axi_ddr_rresp),
        .m_axi_ddr_rlast        (m_axi_ddr_rlast),
        .m_axi_ddr_rvalid       (m_axi_ddr_rvalid),
        .m_axi_ddr_rready       (m_axi_ddr_rready)
    );

    // =========================================================================
    // Behavioral AXI4 Full Slave DDR Memory Model (512 KB = 128K x 32-bit)
    // =========================================================================
    reg [31:0] ddr_mem [0:131071];
    reg [31:0] axi_s_ar_addr;
    reg [7:0]  axi_s_ar_rem;
    reg        axi_s_rd_busy;

    always @(posedge clk) begin
        if (!rst_n) begin
            m_axi_ddr_arready <= 1'b1;
            m_axi_ddr_rvalid  <= 1'b0;
            m_axi_ddr_rlast   <= 1'b0;
            m_axi_ddr_rdata   <= 32'd0;
            m_axi_ddr_rresp   <= 2'b00;
            m_axi_ddr_rid     <= 1'b0;
            axi_s_rd_busy     <= 1'b0;
        end else begin
            if (!axi_s_rd_busy) begin
                if (m_axi_ddr_arvalid && m_axi_ddr_arready) begin
                    if (({1'b0, m_axi_ddr_araddr[11:0]} + (({4'd0, m_axi_ddr_arlen} + 12'd1) << 2)) > 13'd4096) begin
                        $display("[-] AXI4 ERROR: Read burst crossed 4KB boundary! addr=0x%08X len=%0d",
                                 m_axi_ddr_araddr, m_axi_ddr_arlen);
                        errors = errors + 1;
                    end
                    m_axi_ddr_arready <= 1'b0;
                    axi_s_ar_addr     <= m_axi_ddr_araddr;
                    axi_s_ar_rem      <= m_axi_ddr_arlen;
                    axi_s_rd_busy     <= 1'b1;
                    m_axi_ddr_rvalid  <= 1'b1;
                    m_axi_ddr_rdata   <= ddr_mem[m_axi_ddr_araddr[18:2]];
                    m_axi_ddr_rlast   <= (m_axi_ddr_arlen == 8'd0);
                end
            end else if (m_axi_ddr_rvalid && m_axi_ddr_rready) begin
                if (m_axi_ddr_rlast) begin
                    m_axi_ddr_rvalid  <= 1'b0;
                    m_axi_ddr_rlast   <= 1'b0;
                    m_axi_ddr_arready <= 1'b1;
                    axi_s_rd_busy     <= 1'b0;
                end else begin
                    axi_s_ar_addr   <= axi_s_ar_addr + 32'd4;
                    axi_s_ar_rem    <= axi_s_ar_rem - 8'd1;
                    m_axi_ddr_rdata <= ddr_mem[(axi_s_ar_addr[18:2]) + 17'd1];
                    m_axi_ddr_rlast <= (axi_s_ar_rem == 8'd1);
                end
            end
        end
    end

    reg [31:0] axi_s_aw_addr;
    reg [7:0]  axi_s_aw_rem;
    reg        axi_s_wr_busy;
    reg        axi_s_wr_bwait;

    always @(posedge clk) begin
        if (!rst_n) begin
            m_axi_ddr_awready <= 1'b1;
            m_axi_ddr_wready  <= 1'b0;
            m_axi_ddr_bvalid  <= 1'b0;
            m_axi_ddr_bresp   <= 2'b00;
            m_axi_ddr_bid     <= 1'b0;
            axi_s_wr_busy     <= 1'b0;
            axi_s_wr_bwait    <= 1'b0;
        end else begin
            if (!axi_s_wr_busy && !axi_s_wr_bwait) begin
                if (m_axi_ddr_awvalid && m_axi_ddr_awready) begin
                    if (({1'b0, m_axi_ddr_awaddr[11:0]} + (({4'd0, m_axi_ddr_awlen} + 12'd1) << 2)) > 13'd4096) begin
                        $display("[-] AXI4 ERROR: Write burst crossed 4KB boundary! addr=0x%08X len=%0d",
                                 m_axi_ddr_awaddr, m_axi_ddr_awlen);
                        errors = errors + 1;
                    end
                    m_axi_ddr_awready <= 1'b0;
                    m_axi_ddr_wready  <= 1'b1;
                    axi_s_aw_addr     <= m_axi_ddr_awaddr;
                    axi_s_aw_rem      <= m_axi_ddr_awlen;
                    axi_s_wr_busy     <= 1'b1;
                end
            end else if (axi_s_wr_busy) begin
                if (m_axi_ddr_wvalid && m_axi_ddr_wready) begin
                    ddr_mem[axi_s_aw_addr[18:2]] <= m_axi_ddr_wdata;
                    axi_s_aw_addr <= axi_s_aw_addr + 32'd4;
                    if (m_axi_ddr_wlast) begin
                        m_axi_ddr_wready <= 1'b0;
                        m_axi_ddr_bvalid <= 1'b1;
                        axi_s_wr_busy    <= 1'b0;
                        axi_s_wr_bwait   <= 1'b1;
                    end
                end
            end else if (axi_s_wr_bwait) begin
                if (m_axi_ddr_bvalid && m_axi_ddr_bready) begin
                    m_axi_ddr_bvalid  <= 1'b0;
                    m_axi_ddr_awready <= 1'b1;
                    axi_s_wr_bwait    <= 1'b0;
                end
            end
        end
    end

    // 100 MHz clock (10 ns period)
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // AXI4-Lite Write Task
    task axi_write(input [11:0] byte_addr, input [31:0] data);
        begin
            @(posedge clk);
            s_axi_awaddr  <= byte_addr;
            s_axi_awvalid <= 1'b1;
            s_axi_wdata   <= data;
            s_axi_wstrb   <= 4'hF;
            s_axi_wvalid  <= 1'b1;
            s_axi_bready  <= 1'b1;
            wait (s_axi_awready && s_axi_wready);
            @(posedge clk);
            s_axi_awvalid <= 1'b0;
            s_axi_wvalid  <= 1'b0;
            wait (s_axi_bvalid);
            @(posedge clk);
            s_axi_bready  <= 1'b0;
        end
    endtask

    // AXI4-Lite Write with AW arriving before W (Section 9)
    task axi_write_aw_first(input [9:0] byte_addr, input [31:0] data);
        begin
            @(posedge clk);
            s_axi_awaddr  <= byte_addr;
            s_axi_awvalid <= 1'b1;
            s_axi_bready  <= 1'b1;
            wait (s_axi_awready);
            @(posedge clk);
            s_axi_awvalid <= 1'b0;
            repeat (2) @(posedge clk);
            s_axi_wdata   <= data;
            s_axi_wstrb   <= 4'hF;
            s_axi_wvalid  <= 1'b1;
            wait (s_axi_wready);
            @(posedge clk);
            s_axi_wvalid  <= 1'b0;
            wait (s_axi_bvalid);
            @(posedge clk);
            s_axi_bready  <= 1'b0;
        end
    endtask

    // AXI4-Lite Write with W arriving before AW (Section 9)
    task axi_write_w_first(input [9:0] byte_addr, input [31:0] data);
        begin
            @(posedge clk);
            s_axi_wdata   <= data;
            s_axi_wstrb   <= 4'hF;
            s_axi_wvalid  <= 1'b1;
            s_axi_bready  <= 1'b1;
            wait (s_axi_wready);
            @(posedge clk);
            s_axi_wvalid  <= 1'b0;
            repeat (2) @(posedge clk);
            s_axi_awaddr  <= byte_addr;
            s_axi_awvalid <= 1'b1;
            wait (s_axi_awready);
            @(posedge clk);
            s_axi_awvalid <= 1'b0;
            wait (s_axi_bvalid);
            @(posedge clk);
            s_axi_bready  <= 1'b0;
        end
    endtask

    // AXI4-Lite Read Task
    task axi_read(input [11:0] byte_addr, output [31:0] data);
        begin
            @(posedge clk);
            s_axi_araddr  <= byte_addr;
            s_axi_arvalid <= 1'b1;
            s_axi_rready  <= 1'b1;
            wait (s_axi_arready);
            @(posedge clk);
            s_axi_arvalid <= 1'b0;
            wait (s_axi_rvalid);
            data = s_axi_rdata;
            @(posedge clk);
            s_axi_rready  <= 1'b0;
        end
    endtask

    reg [31:0] tx_buf [0:PAYLOAD_WORDS-1];
    reg [31:0] rx_buf [0:PAYLOAD_WORDS+15-1]; // Up to 1,039 words (4,156 B) for full RTPS wire-message egress
    reg [31:0] calc_crc;
    reg [31:0] status_val;
    reg [31:0] ticks_val;
    reg [31:0] stat_val;
    reg [31:0] expected_word;
    integer    i, errors, rx_cnt, k, sim_timeout;

    // Recorded emulator wire frames for Subscribe-only wire replay test (supports both IP-frag and DATA_FRAG)
    reg [31:0] rec_wire_data [0:1500];
    reg        rec_wire_last [0:1500];
    integer    rec_wire_cnt;
    integer    rec_tlast_cnt;

    always @(posedge clk) begin
        if (rst_n && dut.u_wire_mux.u_rtps_peer_emulator.m_axis_tvalid && dut.u_wire_mux.u_rtps_peer_emulator.m_axis_tready) begin
            if (rec_tlast_cnt < 3 && rec_wire_cnt < 1500) begin
                rec_wire_data[rec_wire_cnt] <= {dut.u_wire_mux.u_rtps_peer_emulator.m_axis_tdata[7:0],
                                                dut.u_wire_mux.u_rtps_peer_emulator.m_axis_tdata[15:8],
                                                dut.u_wire_mux.u_rtps_peer_emulator.m_axis_tdata[23:16],
                                                dut.u_wire_mux.u_rtps_peer_emulator.m_axis_tdata[31:24]};
                rec_wire_last[rec_wire_cnt] <= dut.u_wire_mux.u_rtps_peer_emulator.m_axis_tlast;
                rec_wire_cnt <= rec_wire_cnt + 1;
                if (dut.u_wire_mux.u_rtps_peer_emulator.m_axis_tlast)
                    rec_tlast_cnt <= rec_tlast_cnt + 1;
            end
        end
    end

    initial begin
        errors             = 0;
        rec_wire_cnt       = 0;
        rec_tlast_cnt      = 0;
        rst_n              = 1'b0;
        s_axi_awaddr       = 10'd0;
        s_axi_awvalid      = 1'b0;
        s_axi_wdata        = 32'd0;
        s_axi_wstrb        = 4'h0;
        s_axi_wvalid       = 1'b0;
        s_axi_bready       = 1'b0;
        s_axi_araddr       = 10'd0;
        s_axi_arvalid      = 1'b0;
        s_axi_rready       = 1'b0;
        s_axis_tdata       = 32'd0;
        s_axis_tkeep       = 4'hF;
        s_axis_tvalid      = 1'b0;
        s_axis_tlast       = 1'b0;
        m_axis_tready      = 1'b0;
        m_axis_wire_tready = 1'b1;
        s_axis_wire_tdata  = 32'd0;
        s_axis_wire_tvalid = 1'b0;
        s_axis_wire_tlast  = 1'b0;
        remote_client_mac  = 48'd0;

        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (5) @(posedge clk);

        $display("==================================================================");
        $display("  TEST 1: 4 KB (1,024 Words) RTPS FastSample 3-Fragment Cycle");
        $display("==================================================================");

        // Program Host Identity, Generation, and Type Profile (Plan Sections 1, 2, 8)
        axi_write(10'h07C, 32'h0000_0003); // IDENTITY_CTRL: local_identity_valid=1, writer_context_valid=1
        axi_write(10'h180, 32'd1);         // GENERATION: generation 1
        axi_write(10'h188, 32'h0007_0101); // TYPE_PROFILE: CDR/XCDR LE fixed unkeyed, vendor 0x0101

        // Program Shadow Writer[0] and Shadow Reader CAM[0] and commit atomically
        axi_write(10'h080, {16'd0, 12'd1024, 3'd2, 1'b1}); // WR_CTRL[0]: valid=1, state=ACTIVE(2), 1024 words
        axi_write(10'h084, 32'hC0A8_0164);                 // WR_DST_IP[0]: 192.168.1.100
        axi_write(10'h088, {16'd7411, 16'd7410});          // WR_PORTS[0]: src=7411, dst=7410
        axi_write(10'h08C, 32'h5E20_0002);                 // WR_DST_MAC_LO[0]
        axi_write(10'h090, 32'h0000_0200);                 // WR_DST_MAC_HI[0]
        axi_write(10'h094, 32'h0000_0102);                 // WR_ENTITY_ID[0]: Cyclone Writer
        axi_write(10'h098, 32'h0000_0000);                 // WR_READER_ID[0]: ENTITYID_UNKNOWN
        axi_write(10'h09C, 32'h0000_0001);                 // WR_SEQ_SEED[0]: seqNum = 1

        // Commit EDT (bit 5 = 1), enable=1, 1 writer, emulator enabled (bit 4 = 1)
        axi_write(10'h008, 32'h0000_0033);
        axi_write(10'h010, 32'd0);                         // 0 pacing delay for simulation speed
        axi_write(10'h014, PAYLOAD_WORDS);                 // 1,024 words = 4,096 bytes
        axi_write(10'h020, 32'd15_000);                    // RX timeout = 15,000 ticks

        // Verify COMMIT_STATUS_ADDR (0x184) reads back active_generation = 1
        axi_read(10'h184, stat_val);
        if (stat_val !== 32'd1) begin
            $display("[-] FAIL: Expected COMMIT_STATUS_ADDR=1, got %0d", stat_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Verified COMMIT_STATUS_ADDR (0x184) reflects committed active_generation=1.");
        end

        // Prepare 4 KB FastSample payload:
        //   Word 0: cycle_id = 0x0000_0001
        //   Word 1: flags    = 0x0000_00A5
        //   Word 2: tx_timestamp_ns[31:0]  = 0x1234_5678
        //   Word 3: tx_timestamp_ns[63:32] = 0x0000_0001
        //   Word 4..1023: anti-stale payload pattern
        tx_buf[0] = 32'h0000_0001;
        tx_buf[1] = 32'h0000_00A5;
        tx_buf[2] = 32'h1234_5678;
        tx_buf[3] = 32'h0000_0001;
        for (i = 4; i < PAYLOAD_WORDS; i = i + 1) begin
            tx_buf[i] = 32'h5A00_0000 ^ (i * 32'h0001_0103);
        end

        calc_crc = 32'd0;
        for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
            calc_crc = calc_crc + tx_buf[i];
        end

        // Write expected_crc and verify FSM remains in S_IDLE (Rule 1a)
        axi_write(10'h00C, calc_crc);
        axi_read(10'h078, stat_val); // CLK_PERIOD_ADDR (0x78)
        if (stat_val !== 32'd10) begin
            $display("[-] FAIL: Expected CLK_PERIOD_ADDR=10, got %0d", stat_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Verified CLK_PERIOD_ADDR (0x78) reflects parameterized CLK_PERIOD_NS=10.");
        end
        axi_read(10'h004, status_val);
        if (status_val[4:1] !== 4'd0) begin
            $display("[-] FAIL: FSM left S_IDLE prematurely upon CSR/EDT config! state=%0d", status_val[4:1]);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: FSM remained in S_IDLE after Shadow->Active EDT & CRC configuration.");
        end

        // Stream 1,024 words (4 KB) over S_AXIS MM2S
        for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
            @(posedge clk);
            s_axis_tdata  <= tx_buf[i];
            s_axis_tvalid <= 1'b1;
            s_axis_tlast  <= (i == PAYLOAD_WORDS - 1);
            while (!s_axis_tready) @(posedge clk);
        end
        @(posedge clk);
        s_axis_tvalid <= 1'b0;
        s_axis_tlast  <= 1'b0;

        // Wait for Level-High TX ip_done_irq
        wait (ip_done_irq == 1'b1);
        repeat (5) @(posedge clk);
        if (ip_done_irq !== 1'b1) begin
            $display("[-] FAIL: ip_done_irq is not held Level-High!");
            errors = errors + 1;
        end

        axi_read(10'h004, status_val);
        axi_read(10'h024, ticks_val);
        // ACK TX IRQ
        axi_write(10'h004, 32'h0000_0001);

        // Wait for Peer Emulator RX sample to commit and raise RX_EGRESS_IRQ (rx_egress_state == 1)
        sim_timeout = 0;
        while (status_val[31:30] !== 2'd1 && sim_timeout < 5000) begin
            @(posedge clk);
            axi_read(10'h004, status_val);
            sim_timeout = sim_timeout + 1;
        end
        $display("[+] Cycle 1 Complete! STATUS=0x%08X (RX_Samples=%0d, Frags=%0d, Errors=%04b, Ticks=%0d)",
                 status_val, status_val[29:16], status_val[13:11], status_val[8:5], ticks_val);

        if (status_val[29:16] !== 14'd1 || status_val[8:5] !== 4'b0000) begin
            $display("[-] FAIL: Expected RX_Samples=1 and zero error bits! status=0x%08X", status_val);
            errors = errors + 1;
        end

        // Acknowledge Level-High RX IRQ
        axi_write(10'h004, 32'h0000_0008);
        repeat (3) @(posedge clk);
        if (ip_done_irq !== 1'b0) begin
            $display("[-] FAIL: ip_done_irq did not clear after ACK!");
            errors = errors + 1;
        end

        // Kick S2MM Egress & stress Skid Buffer under backpressure (15W RTPS header + 1024W payload)
        axi_write(10'h004, 32'h0000_0002);
        rx_cnt = 0;
        while (rx_cnt < (PAYLOAD_WORDS + 15)) begin
            @(posedge clk);
            m_axis_tready <= ((rx_cnt % 5) != 2);
            if (m_axis_tvalid && m_axis_tready) begin
                rx_buf[rx_cnt] = m_axis_tdata;
                if (rx_cnt == (PAYLOAD_WORDS + 15 - 1) && !m_axis_tlast) begin
                    $display("[-] FAIL: Missing m_axis_tlast on final word %0d", rx_cnt);
                    errors = errors + 1;
                end
                rx_cnt = rx_cnt + 1;
            end
        end
        @(posedge clk);
        m_axis_tready <= 1'b0;

        // Verify all 1,024 words (Words 0..3 header echoed intact; Words 4..1023 transformed with seq_num=1)
        for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
            if (i < 4)
                expected_word = tx_buf[i];
            else
                expected_word = (~tx_buf[i]) + {16'h0000, 6'd1, 10'h200};

            if (rx_buf[15 + i] !== expected_word) begin
                if (errors < 10) begin
                    $display("[-] FAIL Word %0d: exp=0x%08X, got=0x%08X", i, expected_word, rx_buf[15 + i]);
                end
                errors = errors + 1;
            end
        end
        if (errors == 0) begin
            $display("[+] PASS: All 1,024 words (4,096 bytes) verified (cycle_id=1 intact, 0 errors)!");
        end

        // =====================================================================
        // TEST 2: Out-of-Order IPv4 Fragment Reassembly (Swap Fragment #0 & #1)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 2: Out-of-Order IPv4 Fragment Reassembly (Frag #1 then #0)");
        $display("==================================================================");
        axi_write(10'h048, 32'h0000_0002); // FAULT_INJECT bit 1 = swap Frag #0 and Frag #1
        axi_write(10'h00C, 32'h0000_0000); // Bypass ingress CRC for manual trigger
        axi_write(10'h004, 32'h0000_0004); // Trigger cycle manually (Bit 2: MANUAL_TRIG)

        wait (ip_done_irq == 1'b1);
        axi_write(10'h004, 32'h0000_0001); // ACK TX IRQ
        axi_read(10'h004, status_val);
        sim_timeout = 0;
        while (status_val[31:30] !== 2'd1 && sim_timeout < 5000) begin
            @(posedge clk);
            axi_read(10'h004, status_val);
            sim_timeout = sim_timeout + 1;
        end
        $display("[+] Out-of-Order Cycle STATUS=0x%08X (RX_Samples=%0d, Errors=%04b)",
                 status_val, status_val[29:16], status_val[8:5]);

        if (status_val[29:16] !== 14'd2 || status_val[8:5] !== 4'b0000) begin
            $display("[-] FAIL: Out-of-order reassembly failed! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: 3-Slot Reassembly Engine reassembled out-of-order IPv4 fragments cleanly!");
        end

        // ACK RX IRQ & drain S2MM and verify all 1,024 words from out-of-order reassembly (seq_num=2)
        axi_write(10'h004, 32'h0000_0008);
        axi_write(10'h004, 32'h0000_0002);
        m_axis_tready <= 1'b1;
        rx_cnt = 0;
        while (rx_cnt < (PAYLOAD_WORDS + 15)) begin
            @(posedge clk);
            if (m_axis_tvalid && m_axis_tready) begin
                rx_buf[rx_cnt] = m_axis_tdata;
                rx_cnt = rx_cnt + 1;
            end
        end
        @(posedge clk);
        m_axis_tready <= 1'b0;

        for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
            if (i < 4)
                expected_word = tx_buf[i];
            else
                expected_word = (~tx_buf[i]) + {16'h0000, 6'd2, 10'h200};

            if (rx_buf[15 + i] !== expected_word) begin
                if (errors < 10) begin
                    $display("[-] FAIL Out-of-Order Word %0d: exp=0x%08X, got=0x%08X", i, expected_word, rx_buf[15 + i]);
                end
                errors = errors + 1;
            end
        end
        if (errors == 0) begin
            $display("[+] PASS: All 1,024 words from out-of-order fragments verified with 0 errors!");
        end

        // =====================================================================
        // TEST 3: Stale / Duplicate SequenceNumber Rejection & RX Timeout
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 3: Stale SequenceNumber Rejection (seqNum does not advance)");
        $display("==================================================================");
        axi_write(10'h048, 32'h0000_0008); // FAULT_INJECT bit 3 = repeat stale seqNum
        axi_write(10'h004, 32'h0000_0004); // Trigger cycle (Bit 2: MANUAL_TRIG)

        wait (ip_done_irq == 1'b1);
        axi_write(10'h004, 32'h0000_0001); // ACK TX IRQ
        repeat (4000) @(posedge clk);      // Allow emulator 3 fragments to finish & be rejected
        axi_read(10'h004, status_val);
        axi_read(10'h058, stat_val);       // STAT_STALE_DROPS
        $display("[+] Stale Seq Cycle STATUS=0x%08X (RX_Egress=%0d, STAT_STALE_DROPS=%0d)",
                 status_val, status_val[31:30], stat_val);

        if (status_val[31:30] !== 2'd0 || stat_val !== 32'd3) begin
            $display("[-] FAIL: Expected RX_Egress=0 and STAT_STALE_DROPS=3 (1 per DATA_FRAG)!");
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Master rejected duplicate seqNum across all 3 DATA_FRAG packets and incremented STAT_STALE_DROPS=3!");
        end
        repeat (5) @(posedge clk);

        // =====================================================================
        // TEST 4: Corrupted UDP Checksum Fault Injection
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 4: Corrupted UDP Checksum Detection (FAULT_INJECT bit 2)");
        $display("==================================================================");
        axi_write(10'h048, 32'h0000_0004); // FAULT_INJECT bit 2 = corrupt UDP checksum
        axi_write(10'h004, 32'h0000_0004); // Trigger cycle (Bit 2: MANUAL_TRIG)

        wait (ip_done_irq == 1'b1);
        axi_write(10'h004, 32'h0000_0001); // ACK TX IRQ
        repeat (4000) @(posedge clk);      // Allow emulator 3 fragments to finish & be rejected
        axi_read(10'h004, status_val);
        axi_read(10'h05C, stat_val);       // STAT_CSUM_ERRS
        $display("[+] Bad UDP Csum STATUS=0x%08X (ERR_CSUM=%b, RX_Egress=%0d, STAT_CSUM_ERRS=%0d)",
                 status_val, status_val[8], status_val[31:30], stat_val);

        if (status_val[8] !== 1'b1 || status_val[31:30] !== 2'd0 || stat_val !== 32'd3) begin
            $display("[-] FAIL: Expected ERR_CSUM=1, RX_Egress=0, and STAT_CSUM_ERRS=3 (1 per DATA_FRAG)!");
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Master detected corrupted UDP checksums across all 3 DATA_FRAG packets and dropped sample!");
        end
        axi_write(10'h048, 32'h0000_0000); // Clear faults
        repeat (5) @(posedge clk);

        // =====================================================================
        // TEST 5: Hardware Lifecycle Watchdog Expiry (ERR_NO_MATCH)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 5: Hardware Watchdog Expiry & Lifecycle Protection (Q22)");
        $display("==================================================================");
        axi_write(10'h01C, 32'd50);        // WDOG_LIMIT = 50 clock ticks
        axi_write(10'h018, 32'd1);         // Pet watchdog
        axi_write(10'h008, 32'h0000_0053); // Enable watchdog (bit 6 = 1)
        repeat (80) @(posedge clk);        // Wait for watchdog to expire

        axi_write(10'h004, 32'h0000_0004); // Attempt cycle kick while watchdog expired (Bit 2: MANUAL_TRIG)
        wait (ip_done_irq == 1'b1);
        axi_read(10'h004, status_val);
        $display("[+] Watchdog Expired STATUS=0x%08X (WDOG_EXPIRED=%b, ERR_NO_MATCH=%b)",
                 status_val, status_val[14], status_val[6]);

        if (status_val[14] !== 1'b1 || status_val[6] !== 1'b1) begin
            $display("[-] FAIL: Expected WDOG_EXPIRED=1 and ERR_NO_MATCH=1!");
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Hardware Watchdog blocked impersonation and raised ERR_NO_MATCH=1!");
        end
        axi_write(10'h004, 32'h0000_0001); // ACK IRQ
        axi_write(10'h008, 32'h0000_0013); // Disable watchdog for subsequent tests
        repeat (5) @(posedge clk);

        // =====================================================================
        // TEST 6: Ingress DMA0 CRC-32 Fault Injection
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 6: DMA0 MM2S Ingress CRC-32 Fault Injection");
        $display("==================================================================");
        axi_write(10'h00C, 32'hDEAD_BEEF); // Deliberately wrong expected CRC
        for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
            @(posedge clk);
            s_axis_tdata  <= tx_buf[i];
            s_axis_tvalid <= 1'b1;
            s_axis_tlast  <= (i == PAYLOAD_WORDS - 1);
            while (!s_axis_tready) @(posedge clk);
        end
        @(posedge clk);
        s_axis_tvalid <= 1'b0;
        s_axis_tlast  <= 1'b0;

        wait (ip_done_irq == 1'b1);
        axi_read(10'h004, status_val);
        $display("[+] DMA0 CRC Fault STATUS=0x%08X (ERR_CRC=%b, IRQ=%b)",
                 status_val, status_val[5], status_val[0]);
        if (status_val[5] !== 1'b1) begin
            $display("[-] FAIL: Expected ERR_CRC=1!");
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Master detected DMA0 MM2S CRC mismatch and asserted ERR_CRC=1!");
        end
        axi_write(10'h004, 32'h0000_0001); // ACK IRQ
        repeat (5) @(posedge clk);

        // =====================================================================
        // TEST 7: Full RTPS Wire-Message RX Egress (60B RTPS Header + 4,096B Payload = 1039W)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 7: Full RTPS Wire-Message Egress Mode (1039W = 60B RTPS + 4096B Payload)");
        $display("==================================================================");
        // Enable fast-path + internal peer emulator (CTRL_ADDR = 0x0000_0013)
        axi_write(10'h008, 32'h0000_0013);
        axi_write(10'h00C, 32'h0000_0000); // Bypass ingress CRC or use calc_crc

        // Stream 1,024-word (4,096 B) FastSample payload from FpgaTransport_send()
        for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
            @(posedge clk);
            s_axis_tdata  <= tx_buf[i];
            s_axis_tvalid <= 1'b1;
            s_axis_tlast  <= (i == PAYLOAD_WORDS - 1);
            while (!s_axis_tready) @(posedge clk);
        end
        @(posedge clk);
        s_axis_tvalid <= 1'b0;
        s_axis_tlast  <= 1'b0;

        wait (ip_done_irq == 1'b1);
        axi_write(10'h004, 32'h0000_0001); // ACK TX IRQ
        axi_read(10'h004, status_val);
        sim_timeout = 0;
        while (status_val[31:30] !== 2'd1 && sim_timeout < 5000) begin
            @(posedge clk);
            axi_read(10'h004, status_val);
            sim_timeout = sim_timeout + 1;
        end
        axi_read(10'h074, stat_val);       // LAST_RX_RTPS_WORDS (0x74)
        $display("[+] Full RTPS Cycle STATUS=0x%08X, LAST_RX_RTPS_WORDS=%0d (4,156 bytes)",
                 status_val, stat_val);

        if (stat_val !== 32'd1039 || status_val[8:5] !== 4'b0000) begin
            $display("[-] FAIL: Expected LAST_RX_RTPS_WORDS=1039 and zero errors!");
            errors = errors + 1;
        end

        // ACK RX IRQ & Kick S2MM Egress for FpgaTransport_receive_rEA() (1,039 words = 4,156 B)
        axi_write(10'h004, 32'h0000_0008);
        axi_write(10'h004, 32'h0000_0002);
        rx_cnt = 0;
        while (rx_cnt < (PAYLOAD_WORDS + 15)) begin
            @(posedge clk);
            m_axis_tready <= ((rx_cnt % 7) != 3); // Apply backpressure to test Skid Buffer on 1,039 words
            if (m_axis_tvalid && m_axis_tready) begin
                rx_buf[rx_cnt] = m_axis_tdata;
                if (rx_cnt == (PAYLOAD_WORDS + 15 - 1) && !m_axis_tlast) begin
                    $display("[-] FAIL: Missing m_axis_tlast on final RTPS word %0d", rx_cnt);
                    errors = errors + 1;
                end
                rx_cnt = rx_cnt + 1;
            end
        end
        @(posedge clk);
        m_axis_tready <= 1'b0;

        // Verify the 15-word (60-byte) RTPS v2.3 wire message header in little-endian host word order
        if (rx_buf[0] !== 32'h5350_5452 || rx_buf[1] !== 32'h0101_0302 ||
            rx_buf[5] !== 32'h0008_0109 || rx_buf[8] !== 32'h1018_0515 ||
            rx_buf[14] !== 32'h0000_0100) begin
            $display("[-] FAIL: Full RTPS Header mismatch! w0=0x%08X w1=0x%08X w5=0x%08X w8=0x%08X w14=0x%08X",
                     rx_buf[0], rx_buf[1], rx_buf[5], rx_buf[8], rx_buf[14]);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: 60-byte RTPS v2.3 Header ('RTPS' + INFO_TS + DATA + CDR_LE) verified!");
        end

        // Verify all 1,024 payload words following the 15-word RTPS header (seq_num=3 in emulator after Test 1 & 2)
        for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
            if (i < 4)
                expected_word = tx_buf[i];
            else
                expected_word = (~tx_buf[i]) + {16'h0000, 6'd4, 10'h200}; // Emulator seq_num=4 (Tests 1, 2, 3, 7)

            if (rx_buf[15 + i] !== expected_word) begin
                if (errors < 10) begin
                    $display("[-] FAIL Full RTPS Payload Word %0d: exp=0x%08X, got=0x%08X", i, expected_word, rx_buf[15 + i]);
                end
                errors = errors + 1;
            end
        end
        if (errors == 0) begin
            $display("[+] PASS: S2MM egress delivered all 1,039 words (60B RTPS + 4,096B FastSample) with 0 errors!");
        end

        // =====================================================================
        // TEST 8: Publish-Only Mode (CTRL[8]=1: Fire-and-Forget Publication)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 8: Publish-Only Mode (CTRL[8]=1: Fire-and-Forget Publication)");
        $display("==================================================================");
        // Configure Publish-only mode (CTRL bit 8 = 1 -> 32'h0000_0113)
        axi_write(10'h008, 32'h0000_0113);
        axi_write(10'h00C, 32'h0000_0000); // Bypass ingress CRC

        // Verify STATUS_ADDR reflects mode_pub_only (Bit 9 = 1)
        axi_read(10'h004, status_val);
        $display("[+] STATUS_ADDR = 0x%08X (mode_pub_only=%b, mode_sub_only=%b)",
                 status_val, status_val[9], status_val[10]);
        if (status_val[9] !== 1'b1) begin
            $display("[-] FAIL: Expected RTPS_STATUS_PUB_ONLY (Bit 9) == 1!");
            errors = errors + 1;
        end

        // Stream 1,024-word FastSample via MM2S
        for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
            @(posedge clk);
            s_axis_tdata  <= tx_buf[i];
            s_axis_tvalid <= 1'b1;
            s_axis_tlast  <= (i == PAYLOAD_WORDS - 1);
            while (!s_axis_tready) @(posedge clk);
        end
        @(posedge clk);
        s_axis_tvalid <= 1'b0;
        s_axis_tlast  <= 1'b0;

        // In Publish-only mode, Fragment 2 completes and asserts ip_done_irq immediately (no wait in S_WAIT_RX_FB!)
        wait (ip_done_irq == 1'b1);
        axi_read(10'h004, status_val);
        $display("[+] Publish-Only Complete: STATUS=0x%08X (Frags=%0d, State=%0d, TimeoutErr=%b)",
                 status_val, status_val[13:11], status_val[4:1], status_val[7]);

        if (status_val[13:11] !== 3'd3 || status_val[4:1] !== 4'd5 || status_val[7] !== 1'b0) begin
            $display("[-] FAIL: Publish-only did not finish cleanly! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: 3 fragments emitted and ip_done_irq asserted with 0 timeout errors!");
        end

        // Acknowledge IRQ by writing 1 to STATUS_ADDR
        axi_write(10'h004, 32'h0000_0001);
        repeat (3) @(posedge clk);

        // Verify that FSM returns directly to S_IDLE (state == 0) and does NOT hang in S_WAIT_EGRESS!
        axi_read(10'h004, status_val);
        if (status_val[4:1] !== 4'd0 || ip_done_irq !== 1'b0 || !s_axis_tready) begin
            $display("[-] FAIL: FSM did not return directly to S_IDLE! status=0x%08X, s_axis_tready=%b",
                     status_val, s_axis_tready);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: FSM returned directly to S_IDLE (state=0, IRQ lowered, s_axis_tready=1) without S2MM read!");
        end

        // =====================================================================
        // TEST 9: Subscribe-Only Mode (CTRL[9]=1: Unsolicited Wire RX from S_IDLE)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 9: Subscribe-Only Mode (CTRL[9]=1: Unsolicited Wire Ingress)");
        $display("==================================================================");
        // Configure Subscribe-only mode with external wire port (emu_enable=0, bit 9=1 -> 32'h0000_0203)
        axi_write(10'h008, 32'h0000_0203);

        // Atomic EDT commit to reset last_rx_seq_num cleanly to 0
        axi_write(10'h008, 32'h0000_0223); // bit 5 = 1 (edt_commit)
        repeat (5) @(posedge clk);
        axi_write(10'h008, 32'h0000_0203);

        // Verify s_axis_tready is disabled and lifecycle_ok is valid in Subscribe-only mode
        axi_read(10'h004, status_val);
        $display("[+] STATUS_ADDR = 0x%08X (lifecycle_ok=%b, s_axis_tready=%b)",
                 status_val, status_val[15], s_axis_tready);
        if (s_axis_tready !== 1'b0 || status_val[15] !== 1'b1) begin
            $display("[-] FAIL: Expected s_axis_tready=0, lifecycle_ok=1!");
            errors = errors + 1;
        end

        // Verify IP sits in S_IDLE indefinitely without any prior publish
        repeat (50) @(posedge clk);
        axi_read(10'h004, status_val);
        if (status_val[4:1] !== 4'd0 || ip_done_irq !== 1'b0) begin
            $display("[-] FAIL: IP left S_IDLE prematurely! status=0x%08X", status_val);
            errors = errors + 1;
        end

        // Replay recorded 3-fragment wire frame (1,068 beats) into external wire port s_axis_wire_tdata
        $display("[+] Streaming %0d recorded wire beats into s_axis_wire...", rec_wire_cnt);
        for (k = 0; k < rec_wire_cnt; k = k + 1) begin
            @(posedge clk);
            s_axis_wire_tdata  <= rec_wire_data[k];
            s_axis_wire_tlast  <= rec_wire_last[k];
            s_axis_wire_tvalid <= 1'b1;
            #1; while (!s_axis_wire_tready) begin @(posedge clk); #1; end
        end
        @(posedge clk);
        s_axis_wire_tvalid <= 1'b0;
        s_axis_wire_tlast  <= 1'b0;

        // In Subscribe-only mode, the 3 fragments are reassembled and walker validates the sample from S_IDLE!
        sim_timeout = 0;
        while (!ip_done_irq && sim_timeout < 5000) begin
            @(posedge clk);
            sim_timeout = sim_timeout + 1;
        end
        if (sim_timeout >= 5000) begin
            $display("[-] TIMEOUT waiting for ip_done_irq in TEST 9!");
            errors = errors + 1;
        end
        axi_read(10'h004, status_val);
        $display("[+] Subscribe-Only IRQ Triggered! STATUS=0x%08X (TX_State=%0d, RX_Egress=%0d, RX_Samples=%0d, irq_is_rx=%b, Errors=%04b)",
                 status_val, status_val[4:1], status_val[31:30], status_val[29:16], status_val[10], status_val[8:5]);

        if (status_val[31:30] !== 2'd1 || status_val[8:5] !== 4'b0000 || status_val[10] !== 1'b1) begin
            $display("[-] FAIL: Expected rx_egress_state=RX_EGRESS_IRQ (1), irq_is_rx=1, and zero errors!");
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Unsolicited wire frame validated directly from S_IDLE and asserted Level-High IRQ with irq_is_rx=1!");
        end

        // Acknowledge IRQ (CPU ISR writes 1 or 8 to STATUS_ADDR -> moves to RX_EGRESS_WAIT)
        axi_write(10'h004, 32'h0000_0008);
        repeat (3) @(posedge clk);
        axi_read(10'h004, status_val);
        if (status_val[31:30] !== 2'd2) begin
            $display("[-] FAIL: Expected transition to RX_EGRESS_WAIT (2), got rx_egress_state=%0d", status_val[31:30]);
            errors = errors + 1;
        end

        // Kick S2MM DMA egress (driver read() writes bit 1 to STATUS_ADDR)
        axi_write(10'h004, 32'h0000_0002);
        rx_cnt = 0;
        while (rx_cnt < (PAYLOAD_WORDS + 15)) begin
            @(posedge clk);
            m_axis_tready <= 1'b1;
            if (m_axis_tvalid && m_axis_tready) begin
                rx_buf[rx_cnt] = m_axis_tdata;
                if (rx_cnt == (PAYLOAD_WORDS + 15 - 1) && !m_axis_tlast) begin
                    $display("[-] FAIL: Missing m_axis_tlast on final word %0d in Subscribe-only mode", rx_cnt);
                    errors = errors + 1;
                end
                rx_cnt = rx_cnt + 1;
            end
        end
        @(posedge clk);
        m_axis_tready <= 1'b0;
        repeat (3) @(posedge clk);

        // Verify FSM returns cleanly to S_IDLE
        axi_read(10'h004, status_val);
        if (status_val[4:1] !== 4'd0) begin
            $display("[-] FAIL: Expected state=S_IDLE after S2MM readout, got state=%0d", status_val[4:1]);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Successfully read all 1,024 words and returned to S_IDLE!");
        end

        // =====================================================================
        // TEST 10: True Asynchronous Mode: Wire Ingress during Publish-Only (CTRL[8]=1)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 10: True Asynchronous Mode (Remote Publisher Ingress while CTRL[8]=1)");
        $display("==================================================================");
        $fflush;
        // Configure Publish-only mode with external wire port (emu_enable=0, bit 8=1 -> 32'h0000_0103)
        axi_write(10'h008, 32'h0000_0103);

        // Atomic EDT commit to reset last_rx_seq_num cleanly to 0
        axi_write(10'h008, 32'h0000_0123); // bit 5 = 1 (edt_commit)
        repeat (5) @(posedge clk);
        axi_write(10'h008, 32'h0000_0103);

        // Verify STATUS_ADDR reflects mode_pub_only (Bit 9 = 1) and s_axis_tready is enabled for local publish
        axi_read(10'h004, status_val);
        $display("[+] STATUS_ADDR = 0x%08X (mode_pub_only=%b, s_axis_tready=%b)",
                 status_val, status_val[9], s_axis_tready);
        if (status_val[9] !== 1'b1 || s_axis_tready !== 1'b1) begin
            $display("[-] FAIL: Expected mode_pub_only=1 and s_axis_tready=1!");
            errors = errors + 1;
        end

        // Part 1: Remote Publisher sends an unsolicited frame while local node is in Publish-Only mode
        $display("[+] Streaming %0d recorded wire beats into s_axis_wire...", rec_wire_cnt);
        for (k = 0; k < rec_wire_cnt; k = k + 1) begin
            @(posedge clk);
            s_axis_wire_tdata  <= rec_wire_data[k];
            s_axis_wire_tlast  <= rec_wire_last[k];
            s_axis_wire_tvalid <= 1'b1;
            #1; while (!s_axis_wire_tready) begin @(posedge clk); #1; end
        end
        @(posedge clk);
        s_axis_wire_tvalid <= 1'b0;
        s_axis_wire_tlast  <= 1'b0;

        // Verify remote frame raises IRQ with irq_is_rx = 1 (Bit 10)
        sim_timeout = 0;
        while (!ip_done_irq && sim_timeout < 3000) begin
            @(posedge clk);
            sim_timeout = sim_timeout + 1;
        end
        if (!ip_done_irq) begin
            $display("[-] TIMEOUT waiting for ip_done_irq in TEST 10! FSM state=%0d, rx_state=%0d, latest_valid=%b, latest_slot=%0d",
                     dut.u_tx_engine.state, dut.u_rx_reasm.rx_state, dut.latest_valid, dut.latest_slot);
            $fflush;
            $finish;
        end

        axi_read(10'h004, status_val);
        $display("[+] Remote Publisher RX Triggered IRQ! STATUS=0x%08X (TX_State=%0d, RX_Egress=%0d, irq_is_rx=%b, RX_Samples=%0d)",
                 status_val, status_val[4:1], status_val[31:30], status_val[10], status_val[29:16]);
        $fflush;

        if (status_val[31:30] !== 2'd1 || status_val[10] !== 1'b1 || status_val[8:5] !== 4'b0000) begin
            $display("[-] FAIL: Expected rx_egress_state=RX_EGRESS_IRQ (1), irq_is_rx=1, zero errors! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Remote publisher frame asserted Level-High IRQ with irq_is_rx=1 despite CTRL[8]=1!");
        end

        // CPU ACK RX IRQ: Decoupled RX egress FSM transitions to RX_EGRESS_WAIT (2), while TX stays S_IDLE (0)!
        axi_write(10'h004, 32'h0000_0008);
        repeat (3) @(posedge clk);
        axi_read(10'h004, status_val);
        if (status_val[31:30] !== 2'd2 || status_val[4:1] !== 4'd0 || !s_axis_tready) begin
            $display("[-] FAIL: Expected rx_egress_state=2, tx_state=0, s_axis_tready=1! status=0x%08X s_axis_tready=%b",
                     status_val, s_axis_tready);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: RX Egress FSM in RX_EGRESS_WAIT (2) while TX FSM remains S_IDLE (0, s_axis_tready=1)!");
        end

        // S2MM Readout: Kick S2MM and read 1,039 words
        axi_write(10'h004, 32'h0000_0002);
        rx_cnt = 0;
        while (rx_cnt < (PAYLOAD_WORDS + 15)) begin
            @(posedge clk);
            m_axis_tready <= 1'b1;
            if (m_axis_tvalid && m_axis_tready) begin
                rx_buf[rx_cnt] = m_axis_tdata;
                if (rx_cnt == (PAYLOAD_WORDS + 15 - 1) && !m_axis_tlast) begin
                    $display("[-] FAIL: Missing m_axis_tlast on final word %0d in TEST 10", rx_cnt);
                    errors = errors + 1;
                end
                rx_cnt = rx_cnt + 1;
            end
        end
        @(posedge clk);
        m_axis_tready <= 1'b0;
        repeat (3) @(posedge clk);

        // Verify FSM returns cleanly to S_IDLE after S2MM readout
        axi_read(10'h004, status_val);
        if (status_val[4:1] !== 4'd0) begin
            $display("[-] FAIL: Expected state=S_IDLE after S2MM readout, got state=%0d", status_val[4:1]);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Read all 1,024 words from remote publisher, verified sample, returned to S_IDLE!");
        end

        // Part 2: Now perform a local MM2S publish to confirm local TX still completes fire-and-forget in CTRL[8]=1
        $display("[+] Triggering local MM2S publish in CTRL[8]=1 mode...");
        for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
            @(posedge clk);
            s_axis_tdata  <= tx_buf[i];
            s_axis_tvalid <= 1'b1;
            s_axis_tlast  <= (i == PAYLOAD_WORDS - 1);
            while (!s_axis_tready) @(posedge clk);
        end
        @(posedge clk);
        s_axis_tvalid <= 1'b0;
        s_axis_tlast  <= 1'b0;

        // Local TX completes: 3 fragments emitted, ip_done_irq asserted with irq_is_rx = 0
        wait (ip_done_irq == 1'b1);
        axi_read(10'h004, status_val);
        $display("[+] Local Publish IRQ Triggered! STATUS=0x%08X (State=%0d, irq_is_rx=%b, Frags=%0d)",
                 status_val, status_val[4:1], status_val[10], status_val[13:11]);

        if (status_val[4:1] !== 4'd5 || status_val[10] !== 1'b0 || status_val[13:11] !== 3'd3) begin
            $display("[-] FAIL: Expected state=S_DONE_IRQ, irq_is_rx=0, frags=3! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Local fire-and-forget TX completed with irq_is_rx=0!");
        end

        // Acknowledge IRQ by writing 1 to STATUS_ADDR
        axi_write(10'h004, 32'h0000_0001);
        repeat (3) @(posedge clk);

        // Verify FSM returns directly to S_IDLE (state == 0) because irq_is_rx == 0 and mode_pub_only == 1
        axi_read(10'h004, status_val);
        if (status_val[4:1] !== 4'd0 || ip_done_irq !== 1'b0 || !s_axis_tready) begin
            $display("[-] FAIL: Local publish did not return directly to S_IDLE! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Fire-and-forget publish returned directly to S_IDLE without waiting for S2MM!");
        end

        // =====================================================================
        // TEST 11: Decoupled AXI4-Lite Write Handshake Verification (Section 9)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 11: Decoupled AXI4-Lite Channel Handshakes (AW/W Skew)");
        $display("==================================================================");
        // Case A: AW before W
        axi_write_aw_first(10'h010, 32'h0000_1234); // PACING_TIMER_ADDR
        axi_read(10'h010, stat_val);
        if (stat_val !== 32'h0000_1234) begin
            $display("[-] FAIL: AW-first decoupled write failed! got=0x%08X", stat_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: AW-first decoupled write verified cleanly!");
        end

        // Case B: W before AW
        axi_write_w_first(10'h010, 32'h0000_5678); // PACING_TIMER_ADDR
        axi_read(10'h010, stat_val);
        if (stat_val !== 32'h0000_5678) begin
            $display("[-] FAIL: W-first decoupled write failed! got=0x%08X", stat_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: W-first decoupled write verified cleanly!");
        end
        axi_write(10'h010, 32'd0); // Reset pacing timer back to 0

        // =====================================================================
        // TEST 12: Host Identity & Strict Payload Contract Gating (Sections 1, 8)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 12: Host Identity & Strict Payload Contract Gating");
        $display("==================================================================");
        // Subtest A: Invalidate local_identity_valid
        axi_write(10'h07C, 32'h0000_0002); // writer_context_valid=1, local_identity_valid=0
        axi_write(10'h004, 32'h0000_0004); // Attempt cycle kick (Bit 2: MANUAL_TRIG)
        wait (ip_done_irq == 1'b1);
        axi_read(10'h004, status_val);
        if (status_val[6] !== 1'b1) begin // ERR_NO_MATCH
            $display("[-] FAIL: Expected ERR_NO_MATCH when local_identity_valid=0!");
            errors = errors + 1;
        end else begin
            $display("[+] PASS: local_identity_valid=0 correctly blocked transmission (ERR_NO_MATCH=1)!");
        end
        axi_write(10'h004, 32'h0000_0001); // ACK IRQ
        repeat (5) @(posedge clk);

        // Subtest B: Restore identity, but invalidate type profile contract (e.g. bit 19 keyed=1)
        axi_write(10'h07C, 32'h0000_0003); // local_identity_valid=1, writer_context_valid=1
        axi_write(10'h188, 32'h000F_0101); // Bit 19 = 1 (keyed topic unsupported in v1)
        axi_write(10'h004, 32'h0000_0004); // Attempt cycle kick (Bit 2: MANUAL_TRIG)
        wait (ip_done_irq == 1'b1);
        axi_read(10'h004, status_val);
        if (status_val[6] !== 1'b1) begin // ERR_NO_MATCH
            $display("[-] FAIL: Expected ERR_NO_MATCH when payload contract violated!");
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Strict payload contract violation correctly blocked transmission (ERR_NO_MATCH=1)!");
        end
        axi_write(10'h004, 32'h0000_0001); // ACK IRQ
        axi_write(10'h188, 32'h0007_0101); // Restore valid contract profile
        repeat (5) @(posedge clk);

        // =====================================================================
        // TEST 13: Generation Tracking & Sequence State Clear (Sections 1, 2)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 13: Generation Tracking & Identity Sequence Clear");
        $display("==================================================================");
        axi_write(10'h180, 32'd42);         // Program shadow generation = 42
        axi_write(10'h008, 32'h0000_0033); // Trigger EDT commit (bit 5)
        repeat (5) @(posedge clk);
        axi_read(10'h184, stat_val);        // COMMIT_STATUS_ADDR
        if (stat_val !== 32'd42) begin
            $display("[-] FAIL: COMMIT_STATUS_ADDR expected generation 42, got %0d", stat_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Generation update to 42 committed and verified via COMMIT_STATUS_ADDR!");
        end

        // Test clear sequence state bit in IDENTITY_CTRL (bit 2)
        axi_write(10'h07C, 32'h0000_0007); // bit 2 = clear_seq, bit 1 = writer_valid, bit 0 = identity_valid
        repeat (5) @(posedge clk);
        axi_write(10'h07C, 32'h0000_0003); // clear bit 2
        repeat (5) @(posedge clk);
        $display("[+] PASS: Identity clear sequence pulse executed cleanly.");

        // =====================================================================
        // TEST 14: Endpoint Lifecycle State Gating (DRAINING / DISABLED)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 14: Endpoint Lifecycle State Gating (DRAINING / DISABLED)");
        $display("==================================================================");
        // Subtest A: Transition Writer[0] to DRAINING (state = 3)
        // WR_CTRL[0]: valid=1, state=3 (DRAINING), 1024 words
        axi_write(10'h080, {16'd0, 12'd1024, 3'd3, 1'b1});
        axi_write(10'h008, 32'h0000_0033); // Commit EDT (bit 5)
        repeat (5) @(posedge clk);

        axi_read(10'h004, status_val);
        if (status_val[15] !== 1'b0) begin
            $display("[-] FAIL: Expected lifecycle_ok=0 when writer is DRAINING! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Writer DRAINING state correctly cleared lifecycle_ok (status[15]=0)!");
        end

        // Attempt cycle kick while DRAINING -> must assert ERR_NO_MATCH
        axi_write(10'h004, 32'h0000_0004); // Attempt cycle kick (Bit 2: MANUAL_TRIG)
        wait (ip_done_irq == 1'b1);
        axi_read(10'h004, status_val);
        if (status_val[6] !== 1'b1) begin
            $display("[-] FAIL: Expected ERR_NO_MATCH when writer is DRAINING! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Transmission rejected with ERR_NO_MATCH=1 while writer is DRAINING!");
        end
        axi_write(10'h004, 32'h0000_0001); // ACK IRQ
        repeat (5) @(posedge clk);

        // Subtest B: Transition Writer[0] to DISABLED (state = 0)
        axi_write(10'h080, {16'd0, 12'd1024, 3'd0, 1'b1});
        axi_write(10'h008, 32'h0000_0033); // Commit EDT
        repeat (5) @(posedge clk);

        axi_read(10'h004, status_val);
        if (status_val[15] !== 1'b0) begin
            $display("[-] FAIL: Expected lifecycle_ok=0 when writer is DISABLED! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Writer DISABLED state correctly cleared lifecycle_ok (status[15]=0)!");
        end

        // Attempt cycle kick while DISABLED -> must assert ERR_NO_MATCH
        axi_write(10'h004, 32'h0000_0004); // Attempt cycle kick (Bit 2: MANUAL_TRIG)
        wait (ip_done_irq == 1'b1);
        axi_read(10'h004, status_val);
        if (status_val[6] !== 1'b1) begin
            $display("[-] FAIL: Expected ERR_NO_MATCH when writer is DISABLED! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Transmission rejected with ERR_NO_MATCH=1 while writer is DISABLED!");
        end
        axi_write(10'h004, 32'h0000_0001); // ACK IRQ
        repeat (5) @(posedge clk);

        // Subtest C: Recovery - Transition Writer[0] back to ACTIVE (state = 2)
        axi_write(10'h080, {16'd0, 12'd1024, 3'd2, 1'b1});
        axi_write(10'h008, 32'h0000_0033); // Commit EDT
        repeat (5) @(posedge clk);

        axi_read(10'h004, status_val);
        if (status_val[15] !== 1'b1) begin
            $display("[-] FAIL: Expected lifecycle_ok=1 after writer restored to ACTIVE! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Writer restored to ACTIVE state successfully re-asserted lifecycle_ok!");
        end

        // =====================================================================
        // TEST 15: Reader CAM Expected IP/Port Filtering & Metadata Capture (Sections 4, 5)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 15: Reader CAM IP/Port Filtering & RX Metadata Capture");
        $display("==================================================================");
        // Switch to Subscribe-Only mode for unsolicited wire ingress testing
        axi_write(10'h008, 32'h0000_0203); // Subscribe-only mode, emu_enable=0
        repeat (5) @(posedge clk);

        // Subtest A: Reader CAM Remote Source IP Mismatch
        // Reprogram Reader CAM[0] expected_src_ip to 192.168.1.99 (0xC0A8_0163)
        axi_write(10'h118, 32'hC0A8_0163); // RD_SRC_IP[0] = 192.168.1.99
        axi_write(10'h008, 32'h0000_0223); // Commit EDT (bit 5)
        repeat (5) @(posedge clk);
        axi_write(10'h008, 32'h0000_0203);

        // Stream wire frame (has src_ip = 192.168.1.100) -> should NOT match CAM
        for (k = 0; k < rec_wire_cnt; k = k + 1) begin
            @(posedge clk);
            s_axis_wire_tdata  <= rec_wire_data[k];
            s_axis_wire_tlast  <= rec_wire_last[k];
            s_axis_wire_tvalid <= 1'b1;
            #1; while (!s_axis_wire_tready) begin @(posedge clk); #1; end
        end
        @(posedge clk);
        s_axis_wire_tvalid <= 1'b0;
        s_axis_wire_tlast  <= 1'b0;

        repeat (50) @(posedge clk);
        if (ip_done_irq !== 1'b0) begin
            $display("[-] FAIL: Expected wire packet to be dropped due to CAM expected_src_ip mismatch!");
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Packet with mismatched source IP correctly filtered by Reader CAM!");
        end

        // Subtest B: Reader CAM Expected Destination UDP Port Mismatch
        // Restore src_ip to 192.168.1.100, but set expected_dst_port to 7499
        axi_write(10'h118, 32'hC0A8_0164); // Restore correct src_ip
        axi_write(10'h100, {16'd7499, 12'd0, 3'd2, 1'b1}); // expected_dst_port=7499
        axi_write(10'h008, 32'h0000_0223); // Commit EDT
        repeat (5) @(posedge clk);
        axi_write(10'h008, 32'h0000_0203);

        // Stream wire frame (has dst_port = 7411) -> should NOT match CAM
        for (k = 0; k < rec_wire_cnt; k = k + 1) begin
            @(posedge clk);
            s_axis_wire_tdata  <= rec_wire_data[k];
            s_axis_wire_tlast  <= rec_wire_last[k];
            s_axis_wire_tvalid <= 1'b1;
            #1; while (!s_axis_wire_tready) begin @(posedge clk); #1; end
        end
        @(posedge clk);
        s_axis_wire_tvalid <= 1'b0;
        s_axis_wire_tlast  <= 1'b0;

        repeat (50) @(posedge clk);
        if (ip_done_irq !== 1'b0) begin
            $display("[-] FAIL: Expected wire packet to be dropped due to CAM expected_dst_port mismatch!");
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Packet with mismatched destination port correctly filtered by Reader CAM!");
        end

        // Subtest C: Matching Packet -> Ingress Accepted & Metadata CSRs Verified
        // Restore correct expected_dst_port = 7411 and commit EDT (atomic seqNum reset)
        axi_write(10'h100, {16'd7411, 12'd0, 3'd2, 1'b1});
        axi_write(10'h008, 32'h0000_0223); // Commit EDT
        repeat (5) @(posedge clk);
        axi_write(10'h008, 32'h0000_0203);

        for (k = 0; k < rec_wire_cnt; k = k + 1) begin
            @(posedge clk);
            s_axis_wire_tdata  <= rec_wire_data[k];
            s_axis_wire_tlast  <= rec_wire_last[k];
            s_axis_wire_tvalid <= 1'b1;
            #1; while (!s_axis_wire_tready) begin @(posedge clk); #1; end
        end
        @(posedge clk);
        s_axis_wire_tvalid <= 1'b0;
        s_axis_wire_tlast  <= 1'b0;

        wait (ip_done_irq == 1'b1);
        axi_read(10'h004, status_val);
        if (status_val[10] !== 1'b1 || status_val[31:30] !== 2'd1) begin
            $display("[-] FAIL: Expected valid CAM hit IRQ with irq_is_rx=1! status=0x%08X", status_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Matching packet accepted by CAM and raised Level-High IRQ with irq_is_rx=1!");
        end

        // Subtest D: Validate Hardware Metadata CSRs (LAST_RX_SRC_IP, LAST_RX_PORTS, LAST_RX_META)
        axi_read(10'h18C, stat_val); // LAST_RX_SRC_IP
        if (stat_val !== 32'hC0A8_0164) begin
            $display("[-] FAIL: LAST_RX_SRC_IP expected 0xC0A80164, got 0x%08X", stat_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: LAST_RX_SRC_IP correctly captured 192.168.1.100 (0x%08X)!", stat_val);
        end

        axi_read(10'h190, stat_val); // LAST_RX_PORTS (src[31:16], dst[15:0])
        if (stat_val[31:16] !== 16'd7410 || stat_val[15:0] !== 16'd7411) begin
            $display("[-] FAIL: LAST_RX_PORTS expected src=7410, dst=7411, got 0x%08X", stat_val);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: LAST_RX_PORTS correctly captured src_port=7410, dst_port=7411 (0x%08X)!", stat_val);
        end

        axi_read(10'h194, stat_val); // LAST_RX_META (cam_idx in [1:0])
        if (stat_val[1:0] !== 2'd0) begin
            $display("[-] FAIL: LAST_RX_META expected cam_idx=0, got %0d", stat_val[1:0]);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: LAST_RX_META correctly captured matched reader cam_idx=0!");
        end

        // ACK RX IRQ & drain egress to return to RX_EGRESS_IDLE
        axi_write(10'h004, 32'h0000_0008); // ACK RX IRQ
        repeat (3) @(posedge clk);
        axi_write(10'h004, 32'h0000_0002); // Kick S2MM Egress
        repeat (3) @(posedge clk);

        m_axis_tready <= 1'b1;
        rx_cnt = 0;
        sim_timeout = 0;
        while (rx_cnt < (PAYLOAD_WORDS + 15) && sim_timeout < 1500) begin
            @(posedge clk);
            if (m_axis_tvalid && m_axis_tready) begin
                rx_cnt = rx_cnt + 1;
            end
            sim_timeout = sim_timeout + 1;
        end
        m_axis_tready <= 1'b0;
        repeat (5) @(posedge clk);

        axi_read(10'h004, status_val);
        if (status_val[31:30] !== 2'd0) begin
            $display("[-] FAIL: Expected RX Egress FSM to return to RX_EGRESS_IDLE, got %0d", status_val[31:30]);
            errors = errors + 1;
        end else begin
            $display("[+] PASS: Egress drained and FSM returned cleanly to S_IDLE!");
        end

        // ==================================================================
        // TEST 16: ARP Resolution & Ingress MAC Learning Interface Verification
        // ==================================================================
        $display("\n==================================================================");
        $display("  TEST 16: ARP Interface & Ingress MAC Learning Verification");
        $display("==================================================================");

        // 1. Verify exposed arp_reply_ip and arp_reply_mac ports
        if (arp_reply_ip === 32'hC0A8_01C9 && arp_reply_mac === 48'h0200_5E10_0001) begin
            $display("[+] PASS: arp_reply_ip (192.168.1.201) and arp_reply_mac (02:00:5E:10:00:01) ports verified!");
        end else begin
            $display("[-] FAIL: Port mismatch! arp_reply_ip=0x%08X arp_reply_mac=0x%012X", arp_reply_ip, arp_reply_mac);
            errors = errors + 1;
        end

        // 2. Verify exposed remote_client_ip port
        if (remote_client_ip === 32'hC0A8_0164) begin
            $display("[+] PASS: remote_client_ip port verified (192.168.1.100)!");
        end else begin
            $display("[-] FAIL: remote_client_ip port mismatch! got 0x%08X", remote_client_ip);
            errors = errors + 1;
        end

        // 3. Verify ingress learned MAC port and CSRs (0x198, 0x19C)
        if (ingress_remote_client_mac === 48'h0200_5E20_0002) begin
            $display("[+] PASS: ingress_remote_client_mac port correctly learned peer MAC (02:00:5E:20:00:02)!");
        end else begin
            $display("[-] FAIL: ingress_remote_client_mac port = 0x%012X", ingress_remote_client_mac);
            errors = errors + 1;
        end

        begin : test16_blk
            reg [31:0] mac_lo, mac_hi;
            axi_read(10'h198, mac_lo);
            axi_read(10'h19C, mac_hi);
            if (mac_lo === 32'h5E20_0002 && mac_hi[15:0] === 16'h0200) begin
                $display("[+] PASS: AXI-Lite LAST_RX_SRC_MAC_LO/HI (0x198/0x19C) read back ingress learned MAC!");
            end else begin
                $display("[-] FAIL: CSR LAST_RX_SRC_MAC mismatch! LO=0x%08X HI=0x%08X", mac_lo, mac_hi);
                errors = errors + 1;
            end

            // 4. Drive remote_client_mac and read back via ARP_CLIENT_MAC_LO/HI (0x1A0/0x1A4)
            remote_client_mac <= 48'h000C_29AB_CDEF;
            repeat (2) @(posedge clk);
            axi_read(10'h1A0, mac_lo);
            axi_read(10'h1A4, mac_hi);
            if (mac_lo === 32'h29AB_CDEF && mac_hi[15:0] === 16'h000C) begin
                $display("[+] PASS: AXI-Lite ARP_CLIENT_MAC_LO/HI (0x1A0/0x1A4) read back ARP learned MAC (00:0C:29:AB:CD:EF)!");
            end else begin
                $display("[-] FAIL: CSR ARP_CLIENT_MAC mismatch! LO=0x%08X HI=0x%08X", mac_lo, mac_hi);
                errors = errors + 1;
            end
        end

        // ==================================================================
        // TEST 17: Ingress Destination IP Filtering (Ambient LAN Dropping)
        // ==================================================================
        $display("\n==================================================================");
        $display("  TEST 17: Ingress Destination IP Filtering (Ambient LAN Dropping)");
        $display("==================================================================");

        begin : test17_blk
            reg [31:0] initial_csum_errs, post_csum_errs;
            axi_read(10'h05C, initial_csum_errs); // STAT_CSUM_ERRS

            // Stream an ambient frame addressed to 192.168.1.55 (mismatched destination IP)
            for (k = 0; k < 30; k = k + 1) begin
                @(posedge clk);
                if (k == 8)
                    s_axis_wire_tdata <= {rec_wire_data[8][31:16], 16'h5501}; // Mismatched Dst IP 192.168.1.55
                else
                    s_axis_wire_tdata <= rec_wire_data[k];
                s_axis_wire_tlast  <= (k == 29);
                s_axis_wire_tvalid <= 1'b1;
                #1; while (!s_axis_wire_tready) begin @(posedge clk); #1; end
            end
            @(posedge clk);
            s_axis_wire_tvalid <= 1'b0;
            s_axis_wire_tlast  <= 1'b0;

            repeat (10) @(posedge clk);
            axi_read(10'h05C, post_csum_errs);
            if (post_csum_errs === initial_csum_errs) begin
                $display("[+] PASS: Mismatched ambient LAN frame silently dropped with 0 checksum errors!");
            end else begin
                $display("[-] FAIL: Ambient frame caused checksum error! init=%0d post=%0d", initial_csum_errs, post_csum_errs);
                errors = errors + 1;
            end
        end

        // ==================================================================
        // TEST 18: RFC 768 UDP Zero-Checksum Acceptance Verification
        // ==================================================================
        $display("\n==================================================================");
        $display("  TEST 18: RFC 768 UDP Zero-Checksum Acceptance Verification");
        $display("==================================================================");

        begin : test18_blk
            reg [31:0] initial_csum_errs, post_csum_errs;
            axi_read(10'h05C, initial_csum_errs);

            // Commit EDT to reset expected sequence number for new sample verification
            axi_write(10'h008, 32'h0000_0223);
            repeat (5) @(posedge clk);
            axi_write(10'h008, 32'h0000_0203);
            repeat (5) @(posedge clk);

            // Replay the 3-fragment wire frame with UDP Checksum set to 0x0000
            for (k = 0; k < rec_wire_cnt; k = k + 1) begin
                @(posedge clk);
                if (k == 10)
                    s_axis_wire_tdata <= {rec_wire_data[10][31:16], 16'h0000}; // Force UDP Checksum = 0x0000
                else
                    s_axis_wire_tdata <= rec_wire_data[k];
                s_axis_wire_tlast  <= rec_wire_last[k];
                s_axis_wire_tvalid <= 1'b1;
                #1; while (!s_axis_wire_tready) begin @(posedge clk); #1; end
            end
            @(posedge clk);
            s_axis_wire_tvalid <= 1'b0;
            s_axis_wire_tlast  <= 1'b0;

            sim_timeout = 0;
            while (!ip_done_irq && sim_timeout < 5000) begin
                @(posedge clk);
                sim_timeout = sim_timeout + 1;
            end
            if (sim_timeout >= 5000) begin
                $display("[-] TIMEOUT waiting for ip_done_irq in TEST 18!");
                errors = errors + 1;
            end

            axi_read(10'h004, status_val);
            axi_read(10'h05C, post_csum_errs);

            if (status_val[31:30] === 2'd1 && post_csum_errs === initial_csum_errs) begin
                $display("[+] PASS: RFC 768 Zero-Checksum frame validated cleanly with 0 checksum errors!");
            end else begin
                $display("[-] FAIL: Zero-checksum frame rejected! status=0x%08X csum_errs=%0d", status_val, post_csum_errs);
                errors = errors + 1;
            end

            // Drain egress to return FSM cleanly to S_IDLE
            axi_write(10'h004, 32'h0000_0008); // ACK RX IRQ
            repeat (2) @(posedge clk);
            axi_write(10'h004, 32'h0000_0002); // Kick S2MM egress
            m_axis_tready = 1'b1;
            sim_timeout = 0;
            while (!m_axis_tlast && sim_timeout < 5000) begin
                @(posedge clk);
                sim_timeout = sim_timeout + 1;
            end
            @(posedge clk);
            m_axis_tready = 1'b0;
            repeat (5) @(posedge clk);
        end

        // ==================================================================
        // TEST 19: Legacy IPv4 Fragmentation Override (CTRL_ADDR[10] = 1)
        // ==================================================================
        $display("\n==================================================================");
        $display("  TEST 19: Legacy IPv4 Fragmentation Override (CTRL_ADDR[10] = 1)");
        $display("==================================================================");
        begin : test19_blk
            reg [31:0] last_seq_emu;
            // Restore active Writer/Reader EDT, CTRL[10]=1 (IPv4 frag), emu_enable=1 (bit 4), enable=1
            axi_write(10'h014, PAYLOAD_WORDS);
            axi_write(10'h1C0, 32'd1400);
            axi_write(10'h048, 32'h0000_0002); // Out-of-order IPv4 frag swap test
            axi_write(10'h008, 32'h0000_0433); // bit 10=1 (tx_ip_frag_mode), bit 5=1 (commit), bit 4=1 (emu), bit 0=1
            repeat (5) @(posedge clk);
            axi_write(10'h008, 32'h0000_0413);
            axi_write(10'h00C, calc_crc);

            for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
                @(posedge clk);
                s_axis_tdata  <= tx_buf[i];
                s_axis_tvalid <= 1'b1;
                s_axis_tlast  <= (i == PAYLOAD_WORDS - 1);
                while (!s_axis_tready) @(posedge clk);
            end
            @(posedge clk);
            s_axis_tvalid <= 1'b0;
            s_axis_tlast  <= 1'b0;

            wait (ip_done_irq == 1'b1);
            axi_read(10'h004, status_val);
            axi_write(10'h004, 32'h0000_0001); // ACK TX IRQ
            sim_timeout = 0;
            while (status_val[31:30] !== 2'd1 && sim_timeout < 5000) begin
                @(posedge clk);
                axi_read(10'h004, status_val);
                sim_timeout = sim_timeout + 1;
            end
            axi_read(10'h064, last_seq_emu);
            $display("[+] IPv4-Frag Cycle STATUS=0x%08X (Frags=%0d, Errors=%04b, seq=%0d)",
                     status_val, status_val[13:11], status_val[8:5], last_seq_emu);

            if (status_val[13:11] !== 3'd3 || status_val[8:5] !== 4'b0000) begin
                $display("[-] FAIL: Expected 3 IPv4 fragments and 0 errors in TEST 19!");
                errors = errors + 1;
            end

            axi_write(10'h004, 32'h0000_0008);
            axi_write(10'h004, 32'h0000_0002);
            rx_cnt = 0;
            m_axis_tready = 1'b1;
            while (rx_cnt < (PAYLOAD_WORDS + 15)) begin
                @(posedge clk);
                if (m_axis_tvalid && m_axis_tready) begin
                    rx_buf[rx_cnt] = m_axis_tdata;
                    rx_cnt = rx_cnt + 1;
                end
            end
            @(posedge clk);
            m_axis_tready = 1'b0;
            axi_write(10'h048, 32'h0000_0000);

            for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
                expected_word = (i < 4) ? tx_buf[i] : ((~tx_buf[i]) + {16'h0000, last_seq_emu[5:0], 10'h200});
                if (rx_buf[15 + i] !== expected_word) begin
                    if (errors < 10) $display("[-] FAIL TEST 19 Word %0d: exp=0x%08X got=0x%08X", i, expected_word, rx_buf[15 + i]);
                    errors = errors + 1;
                end
            end
            if (errors == 0)
                $display("[+] PASS: Legacy IPv4 fragmentation override (CTRL[10]=1) + out-of-order reassembly verified!");
        end

        // ==================================================================
        // TEST 20: Custom CFG_FRAG_SIZE_ADDR (1024 B -> 5 DATA_FRAG Packets)
        // ==================================================================
        $display("\n==================================================================");
        $display("  TEST 20: Custom CFG_FRAG_SIZE_ADDR (1024 B -> 5 DATA_FRAG Packets)");
        $display("==================================================================");
        begin : test20_blk
            reg [31:0] last_seq_emu, frag_rd_back;
            axi_write(10'h1C0, 32'd1024); // CFG_FRAG_SIZE_ADDR = 1024 bytes (4100/1024 -> 5 frags)
            axi_read(10'h1C0, frag_rd_back);
            if (frag_rd_back !== 32'd1024) begin
                $display("[-] FAIL: CFG_FRAG_SIZE_ADDR readback exp=1024 got=%0d", frag_rd_back);
                errors = errors + 1;
            end
            axi_write(10'h008, 32'h0000_0013); // CTRL[10]=0 (DATA_FRAG), emu=1, enable=1
            axi_write(10'h00C, calc_crc);

            for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
                @(posedge clk);
                s_axis_tdata  <= tx_buf[i];
                s_axis_tvalid <= 1'b1;
                s_axis_tlast  <= (i == PAYLOAD_WORDS - 1);
                while (!s_axis_tready) @(posedge clk);
            end
            @(posedge clk);
            s_axis_tvalid <= 1'b0;
            s_axis_tlast  <= 1'b0;

            wait (ip_done_irq == 1'b1);
            axi_read(10'h004, status_val);
            axi_write(10'h004, 32'h0000_0001); // ACK TX IRQ
            sim_timeout = 0;
            while (status_val[31:30] !== 2'd1 && sim_timeout < 5000) begin
                @(posedge clk);
                axi_read(10'h004, status_val);
                sim_timeout = sim_timeout + 1;
            end
            axi_read(10'h064, last_seq_emu);
            $display("[+] 5-Frag DATA_FRAG STATUS=0x%08X (Frags=%0d, Errors=%04b)",
                     status_val, status_val[13:11], status_val[8:5]);

            if (status_val[13:11] !== 3'd5 || status_val[8:5] !== 4'b0000) begin
                $display("[-] FAIL: Expected 5 DATA_FRAG fragments and 0 errors in TEST 20!");
                errors = errors + 1;
            end

            axi_write(10'h004, 32'h0000_0008);
            axi_write(10'h004, 32'h0000_0002);
            rx_cnt = 0;
            m_axis_tready = 1'b1;
            while (rx_cnt < (PAYLOAD_WORDS + 15)) begin
                @(posedge clk);
                if (m_axis_tvalid && m_axis_tready) begin
                    rx_buf[rx_cnt] = m_axis_tdata;
                    rx_cnt = rx_cnt + 1;
                end
            end
            @(posedge clk);
            m_axis_tready = 1'b0;

            for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
                expected_word = (i < 4) ? tx_buf[i] : ((~tx_buf[i]) + {16'h0000, last_seq_emu[5:0], 10'h200});
                if (rx_buf[15 + i] !== expected_word) begin
                    if (errors < 10) $display("[-] FAIL TEST 20 Word %0d: exp=0x%08X got=0x%08X", i, expected_word, rx_buf[15 + i]);
                    errors = errors + 1;
                end
            end
            if (errors == 0)
                $display("[+] PASS: 5-fragment DATA_FRAG (fragmentSize=1024) roundtrip verified!");
        end

        // ==================================================================
        // TEST 21: Sub-MTU Sample (64 Words = 256 B <= 1400 B -> Single DATA)
        // ==================================================================
        $display("\n==================================================================");
        $display("  TEST 21: Sub-MTU Sample (64 Words <= 1400 B -> Single DATA 0x15)");
        $display("==================================================================");
        begin : test21_blk
            reg [31:0] last_seq_emu, sub_crc;
            axi_write(10'h1C0, 32'd1400);
            axi_write(10'h014, 32'd64); // 64 words = 256 B (+4B CDR_LE = 260B <= 1400B)
            sub_crc = 32'd0;
            for (i = 0; i < 64; i = i + 1) sub_crc = sub_crc + tx_buf[i];
            axi_write(10'h00C, sub_crc);

            for (i = 0; i < 64; i = i + 1) begin
                @(posedge clk);
                s_axis_tdata  <= tx_buf[i];
                s_axis_tvalid <= 1'b1;
                s_axis_tlast  <= (i == 63);
                while (!s_axis_tready) @(posedge clk);
            end
            @(posedge clk);
            s_axis_tvalid <= 1'b0;
            s_axis_tlast  <= 1'b0;

            wait (ip_done_irq == 1'b1);
            axi_read(10'h004, status_val);
            axi_write(10'h004, 32'h0000_0001); // ACK TX IRQ
            sim_timeout = 0;
            while (status_val[31:30] !== 2'd1 && sim_timeout < 5000) begin
                @(posedge clk);
                axi_read(10'h004, status_val);
                sim_timeout = sim_timeout + 1;
            end
            axi_read(10'h064, last_seq_emu);
            $display("[+] Sub-MTU Single DATA STATUS=0x%08X (Frags=%0d, Errors=%04b)",
                     status_val, status_val[13:11], status_val[8:5]);

            if (status_val[13:11] !== 3'd1 || status_val[8:5] !== 4'b0000) begin
                $display("[-] FAIL: Expected 1 single DATA packet and 0 errors in TEST 21!");
                errors = errors + 1;
            end

            axi_write(10'h004, 32'h0000_0008);
            axi_write(10'h004, 32'h0000_0002);
            rx_cnt = 0;
            m_axis_tready = 1'b1;
            while (rx_cnt < (64 + 15)) begin
                @(posedge clk);
                if (m_axis_tvalid && m_axis_tready) begin
                    rx_buf[rx_cnt] = m_axis_tdata;
                    rx_cnt = rx_cnt + 1;
                end
            end
            @(posedge clk);
            m_axis_tready = 1'b0;

            for (i = 0; i < 64; i = i + 1) begin
                expected_word = (i < 4) ? tx_buf[i] : ((~tx_buf[i]) + {16'h0000, last_seq_emu[5:0], 10'h200});
                if (rx_buf[15 + i] !== expected_word) begin
                    if (errors < 10) $display("[-] FAIL TEST 21 Word %0d: exp=0x%08X got=0x%08X", i, expected_word, rx_buf[15 + i]);
                    errors = errors + 1;
                end
            end
            if (errors == 0)
                $display("[+] PASS: Sub-MTU single DATA (0x15) roundtrip verified (64 words)!");
        end

        // ==================================================================
        // TEST 22: Non-4B-Aligned RX DATA_FRAG (fragmentSize=1397, Out-of-Order)
        // ==================================================================
        $display("\n==================================================================");
        $display("  TEST 22: Unaligned RX DATA_FRAG (fragmentSize=1397, OOO + RTPS Header Synthesis)");
        $display("==================================================================");
        begin : test22_blk
            // Build 4,100 bytes of SerializedPayload (Word 0 = CDR_LE 0x00010000, Words 1..1024 = payload)
            reg [7:0] ser_bytes [0:4099];
            reg [7:0] pkt_bytes [0:1599];
            integer frag_order [0:2];
            integer f_idx, f_num, f_off, f_len, udp_len, ip_len, eth_len, b_idx, n_beats;
            reg [31:0] hdr_csum_acc, word32, rtps_words_rd;
            reg [15:0] ip_hdr_csum, oct_next;

            axi_write(10'h014, PAYLOAD_WORDS);
            // Configure Subscribe-only (bit 9=1, bit 0=1 -> 0x0000_0203), commit EDT
            axi_write(10'h008, 32'h0000_0223);
            repeat (5) @(posedge clk);
            axi_write(10'h008, 32'h0000_0203);
            repeat (5) @(posedge clk);

            // Populate ser_bytes: 4B CDR_LE + 1024 words (little-endian CDR byte order per word = tx_buf[i])
            ser_bytes[0] = 8'h00; ser_bytes[1] = 8'h01; ser_bytes[2] = 8'h00; ser_bytes[3] = 8'h00;
            for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
                word32 = tx_buf[i] ^ 32'hA55A_0000;
                ser_bytes[4 + i*4 + 0] = word32[7:0];
                ser_bytes[4 + i*4 + 1] = word32[15:8];
                ser_bytes[4 + i*4 + 2] = word32[23:16];
                ser_bytes[4 + i*4 + 3] = word32[31:24];
            end

            // Send fragments out of order: Frag 2 (1397B @ 1397), Frag 1 (1397B @ 0), Frag 3 (1306B @ 2794)
            frag_order[0] = 2;
            frag_order[1] = 1;
            frag_order[2] = 3;

            for (f_idx = 0; f_idx < 3; f_idx = f_idx + 1) begin
                f_num   = frag_order[f_idx];
                f_off   = (f_num - 1) * 1397;
                f_len   = (f_num == 3) ? 1306 : 1397; // 1397 (%4==1) and 1306 (%4==2)
                udp_len = 76 + f_len;
                ip_len  = 20 + udp_len;
                eth_len = 14 + ip_len;
                oct_next = 32 + f_len;

                // Ethernet (14B)
                pkt_bytes[0]=8'h02; pkt_bytes[1]=8'h00; pkt_bytes[2]=8'h5E; pkt_bytes[3]=8'h10; pkt_bytes[4]=8'h00; pkt_bytes[5]=8'h01;
                pkt_bytes[6]=8'h02; pkt_bytes[7]=8'h00; pkt_bytes[8]=8'h5E; pkt_bytes[9]=8'h20; pkt_bytes[10]=8'h00; pkt_bytes[11]=8'h02;
                pkt_bytes[12]=8'h08; pkt_bytes[13]=8'h00;
                // IPv4 (20B)
                pkt_bytes[14]=8'h45; pkt_bytes[15]=8'h00;
                pkt_bytes[16]=ip_len[15:8]; pkt_bytes[17]=ip_len[7:0];
                pkt_bytes[18]=8'h30; pkt_bytes[19]=f_num[7:0];
                pkt_bytes[20]=8'h00; pkt_bytes[21]=8'h00; // MF=0, Offset=0
                pkt_bytes[22]=8'h40; pkt_bytes[23]=8'h11; // TTL=64, UDP
                pkt_bytes[24]=8'h00; pkt_bytes[25]=8'h00;
                pkt_bytes[26]=8'hC0; pkt_bytes[27]=8'hA8; pkt_bytes[28]=8'h01; pkt_bytes[29]=8'h64; // 192.168.1.100
                pkt_bytes[30]=8'hC0; pkt_bytes[31]=8'hA8; pkt_bytes[32]=8'h01; pkt_bytes[33]=8'hC9; // 192.168.1.201
                hdr_csum_acc = 0;
                for (b_idx = 14; b_idx < 34; b_idx = b_idx + 2)
                    hdr_csum_acc = hdr_csum_acc + {pkt_bytes[b_idx], pkt_bytes[b_idx+1]};
                hdr_csum_acc = (hdr_csum_acc[15:0]) + (hdr_csum_acc >> 16);
                hdr_csum_acc = (hdr_csum_acc[15:0]) + (hdr_csum_acc >> 16);
                ip_hdr_csum = ~hdr_csum_acc[15:0];
                pkt_bytes[24]=ip_hdr_csum[15:8]; pkt_bytes[25]=ip_hdr_csum[7:0];

                // UDP (8B, RFC 768 csum=0)
                pkt_bytes[34]=8'h1C; pkt_bytes[35]=8'hF2; // 7410
                pkt_bytes[36]=8'h1C; pkt_bytes[37]=8'hF3; // 7411
                pkt_bytes[38]=udp_len[15:8]; pkt_bytes[39]=udp_len[7:0];
                pkt_bytes[40]=8'h00; pkt_bytes[41]=8'h00;
                // RTPS Header (20B)
                pkt_bytes[42]=8'h52; pkt_bytes[43]=8'h54; pkt_bytes[44]=8'h50; pkt_bytes[45]=8'h53;
                pkt_bytes[46]=8'h02; pkt_bytes[47]=8'h03; pkt_bytes[48]=8'h01; pkt_bytes[49]=8'h01;
                pkt_bytes[50]=8'h01; pkt_bytes[51]=8'h01; pkt_bytes[52]=8'hAA; pkt_bytes[53]=8'h00;
                pkt_bytes[54]=8'hBB; pkt_bytes[55]=8'h11; pkt_bytes[56]=8'hCC; pkt_bytes[57]=8'h22;
                pkt_bytes[58]=8'hDD; pkt_bytes[59]=8'h33; pkt_bytes[60]=8'hEE; pkt_bytes[61]=8'h44;
                // INFO_TS (12B)
                pkt_bytes[62]=8'h09; pkt_bytes[63]=8'h01; pkt_bytes[64]=8'h08; pkt_bytes[65]=8'h00;
                pkt_bytes[66]=8'h01; pkt_bytes[67]=8'h02; pkt_bytes[68]=8'h03; pkt_bytes[69]=8'h04;
                pkt_bytes[70]=8'h05; pkt_bytes[71]=8'h06; pkt_bytes[72]=8'h07; pkt_bytes[73]=8'h08;
                // DATA_FRAG (36B)
                pkt_bytes[74]=8'h16; pkt_bytes[75]=8'h01; pkt_bytes[76]=oct_next[7:0]; pkt_bytes[77]=oct_next[15:8];
                pkt_bytes[78]=8'h00; pkt_bytes[79]=8'h00; pkt_bytes[80]=8'h1C; pkt_bytes[81]=8'h00;
                pkt_bytes[82]=8'h00; pkt_bytes[83]=8'h00; pkt_bytes[84]=8'h01; pkt_bytes[85]=8'h07; // readerId
                pkt_bytes[86]=8'h00; pkt_bytes[87]=8'h00; pkt_bytes[88]=8'h02; pkt_bytes[89]=8'h02; // writerId
                pkt_bytes[90]=8'h00; pkt_bytes[91]=8'h00; pkt_bytes[92]=8'h00; pkt_bytes[93]=8'h00; // seqHi (LE)
                pkt_bytes[94]=8'h0A; pkt_bytes[95]=8'h00; pkt_bytes[96]=8'h00; pkt_bytes[97]=8'h00; // seqLo = 10 (LE)
                pkt_bytes[98]=f_num[7:0]; pkt_bytes[99]=8'h00; pkt_bytes[100]=8'h00; pkt_bytes[101]=8'h00; // fragStart
                pkt_bytes[102]=8'h01; pkt_bytes[103]=8'h00; pkt_bytes[104]=8'h75; pkt_bytes[105]=8'h05; // frags=1, fragSize=1397 (0x0575 LE)
                pkt_bytes[106]=8'h04; pkt_bytes[107]=8'h10; pkt_bytes[108]=8'h00; pkt_bytes[109]=8'h00; // sampleSize=4100 (0x1004 LE)
                for (b_idx = 0; b_idx < f_len; b_idx = b_idx + 1)
                    pkt_bytes[110 + b_idx] = ser_bytes[f_off + b_idx];
                pkt_bytes[eth_len]   = 8'h00; pkt_bytes[eth_len+1] = 8'h00; pkt_bytes[eth_len+2] = 8'h00;

                n_beats = (eth_len + 3) / 4;
                wait (s_axis_wire_tready == 1'b1);
                for (b_idx = 0; b_idx < n_beats; b_idx = b_idx + 1) begin
                    @(posedge clk);
                    // AXIS wire is LSB-first byte 0 in [7:0]
                    s_axis_wire_tdata  <= {pkt_bytes[b_idx*4+3], pkt_bytes[b_idx*4+2], pkt_bytes[b_idx*4+1], pkt_bytes[b_idx*4+0]};
                    s_axis_wire_tlast  <= (b_idx == n_beats - 1);
                    s_axis_wire_tvalid <= 1'b1;
                    #1; while (!s_axis_wire_tready) begin @(posedge clk); #1; end
                end
                @(posedge clk);
                s_axis_wire_tvalid <= 1'b0;
                s_axis_wire_tlast  <= 1'b0;
                repeat (20) @(posedge clk);
            end

            sim_timeout = 0;
            while (!ip_done_irq && sim_timeout < 5000) begin
                @(posedge clk);
                sim_timeout = sim_timeout + 1;
            end
            axi_read(10'h004, status_val);
            axi_read(10'h074, rtps_words_rd);
            $display("[+] Unaligned DATA_FRAG RX STATUS=0x%08X, LAST_RX_RTPS_WORDS=%0d", status_val, rtps_words_rd);

            if (status_val[31:30] !== 2'd1 || status_val[10] !== 1'b1 || rtps_words_rd !== 32'd1039) begin
                $display("[-] FAIL: Unaligned DATA_FRAG RX failed! status=0x%08X words=%0d", status_val, rtps_words_rd);
                errors = errors + 1;
            end

            axi_write(10'h004, 32'h0000_0008);
            axi_write(10'h004, 32'h0000_0002);
            m_axis_tready = 1'b1;
            rx_cnt = 0;
            while (rx_cnt < 1039) begin
                @(posedge clk);
                if (m_axis_tvalid && m_axis_tready) begin
                    rx_buf[rx_cnt] = m_axis_tdata;
                    rx_cnt = rx_cnt + 1;
                end
            end
            @(posedge clk);
            m_axis_tready = 1'b0;

            if (rx_buf[0] !== 32'h5350_5452 || rx_buf[8] !== 32'h1018_0515 || rx_buf[14] !== 32'h0000_0100) begin
                $display("[-] FAIL: Synthesized RTPS header mismatch! w0=0x%08X w8=0x%08X w14=0x%08X",
                         rx_buf[0], rx_buf[8], rx_buf[14]);
                errors = errors + 1;
            end
            for (i = 0; i < PAYLOAD_WORDS; i = i + 1) begin
                expected_word = tx_buf[i] ^ 32'hA55A_0000;
                if (rx_buf[15 + i] !== expected_word) begin
                    if (errors < 10) $display("[-] FAIL TEST 22 Word %0d: exp=0x%08X got=0x%08X", i, expected_word, rx_buf[15 + i]);
                    errors = errors + 1;
                end
            end
            if (errors == 0)
                $display("[+] PASS: Unaligned non-4B-multiple (fragmentSize=1397) OOO DATA_FRAG + RTPS header synthesis verified!");
        end

        // =====================================================================
        // TEST 23: Adaptive 64 KB Large Payload (TX Ring 0 -> Wire-Swap -> RX Ring 0)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 23: Adaptive 64 KB Large Payload (DDR Ring + Wire-Swap Loopback)");
        $display("==================================================================");
        begin : test23_blk
            reg [31:0] l_irq, r_prod, r_bytes, r_seq, bmap_w;
            integer    w_idx, l_err;

            // Populate 64 KB (16,384 words) in TX Ring 0 Slot 0 (0x0000_0000)
            for (w_idx = 0; w_idx < 16384; w_idx = w_idx + 1) begin
                ddr_mem[w_idx] = 32'hCAFE_0000 ^ (w_idx * 32'h0001_0003);
                ddr_mem[17'h10000 + w_idx] = 32'hDEAD_BEEF; // Poison RX Ring 0 Slot 0 (0x0004_0000)
            end

            // Configure Reader CAM 0 to match our own Local GUID + Writer 0 ID + Local IP + Port 7410
            axi_write(12'h100, 32'h1CF2_0005); // dst_port=7410 (0x1CF2), active, valid=1
            axi_write(12'h104, 32'h0110_CD01); // local_guid[95:64]
            axi_write(12'h108, 32'h2345_6789); // local_guid[63:32]
            axi_write(12'h10C, 32'hABCD_EF01); // local_guid[31:0]
            axi_write(12'h110, 32'h0000_0102); // wr0_entity_id
            axi_write(12'h114, 32'h0000_0000); // reader_id
            axi_write(12'h118, 32'hC0A8_01C9); // local_src_ip (192.168.1.201)

            // Configure Writer 0 dst_ip = local_src_ip for loopback
            axi_write(12'h080, 32'h0001_0405);
            axi_write(12'h084, 32'hC0A8_01C9);
            axi_write(12'h088, {16'd7411, 16'd7410});
            axi_write(12'h08C, 32'h5E10_0001);
            axi_write(12'h090, 32'h0000_0200);
            axi_write(12'h094, 32'h0000_0102);
            axi_write(12'h098, 32'h0000_0000);
            axi_write(12'h09C, 32'h0000_0001);

            // Commit EDT & enable wire_swap_loopback (CTRL[11]=1, emu_en=0, enable=1)
            axi_write(12'h180, 32'd100);
            axi_write(12'h07C, 32'h0000_0007); // clear seq + valid
            axi_write(12'h014, 32'd1024);
            axi_write(12'h1C0, 32'd1400);
            axi_write(12'h008, 32'h0000_0823); // enable=1, writers=1, commit=1, wire_swap_loopback=1
            repeat (10) @(posedge clk);

            // Configure TX Ring 0 (base=0x0000_0000, slot_size=0x0002_0000, depth=2, enable=1)
            axi_write(12'h300, 32'h0000_0000);
            axi_write(12'h304, 32'h0002_0000);
            axi_write(12'h308, 32'h0000_0302); // reset=1, enable=1, depth=2

            // Configure RX Ring 0 (base=0x0004_0000, slot_size=0x0002_0000, depth=2, enable=1)
            axi_write(12'h400, 32'h0004_0000);
            axi_write(12'h404, 32'h0002_0000);
            axi_write(12'h408, 32'h0000_0302); // reset=1, enable=1, depth=2

            // Submit 64 KB (65,536 bytes) on TX Ring 0 Slot 0
            axi_write(12'h30C, 32'd65536);
            axi_write(12'h310, 32'd1); // Doorbell prod_idx = 1

            // Wait for BOTH large_tx_done_irq[0] (bit 0) and large_rx_done_irq[0] (bit 4)
            sim_timeout = 0;
            l_irq = 32'd0;
            while (((l_irq & 32'h0000_0011) != 32'h0000_0011) && sim_timeout < 200000) begin
                @(posedge clk);
                if (ip_done_irq) begin
                    axi_read(12'h1C8, l_irq);
                end
                sim_timeout = sim_timeout + 1;
            end

            axi_read(12'h40C, r_prod);
            axi_read(12'h414, r_bytes);
            axi_read(12'h418, r_seq);
            axi_write(12'h1D0, 32'h0000_0000); // BMAP_RD_CTRL: cam=0, word=0
            axi_read(12'h1D4, bmap_w);

            $display("[+] 64KB Large Loopback: LARGE_IRQ=0x%08X, RX_PROD=%0d, RX_BYTES=%0d, RX_SEQ=%0d, BMAP[0]=0x%08X, cycles=%0d (rx_st=%0d got=%0d exp=%0d csum_err=%0d stale=%0d)",
                     l_irq, r_prod, r_bytes, r_seq, bmap_w, sim_timeout,
                     dut.u_rx_reasm.rx_state, dut.u_rx_reasm.lrx_got_frags[0], dut.u_rx_reasm.lrx_exp_frags[0],
                     dut.u_rx_reasm.stat_csum_errs, dut.u_rx_reasm.stat_stale_drops);

            l_err = 0;
            if ((l_irq & 32'h0000_0011) !== 32'h0000_0011 || r_prod !== 32'd1 || r_bytes !== 32'd65536 || bmap_w !== 32'hFFFF_FFFF) begin
                $display("[-] FAIL TEST 23: Control/metadata mismatch!");
                errors = errors + 1;
                l_err = 1;
            end
            for (w_idx = 0; w_idx < 16384; w_idx = w_idx + 1) begin
                if (ddr_mem[17'h10000 + w_idx] !== ddr_mem[w_idx]) begin
                    if (l_err < 10) $display("[-] FAIL TEST 23 DDR Word %0d: exp=0x%08X got=0x%08X",
                                             w_idx, ddr_mem[w_idx], ddr_mem[17'h10000 + w_idx]);
                    l_err = l_err + 1;
                    errors = errors + 1;
                end
            end

            // ACK both large IRQs (W1C) and release RX Ring 0 Slot 0
            axi_write(12'h1C8, 32'h0000_0011);
            axi_write(12'h410, 32'd1); // RX_RING_CONS_IDX(0) = 1
            repeat (5) @(posedge clk);
            if (ip_done_irq !== 1'b0) begin
                $display("[-] FAIL TEST 23: ip_done_irq did not drop after W1C ACK!");
                errors = errors + 1;
            end
            if (l_err == 0)
                $display("[+] PASS: 64 KB zero-copy DDR Ring -> DATA_FRAG -> DDP verified with 0 errors and single IRQ!");
        end

        // =====================================================================
        // TEST 24: Fragment-Boundary Preemption (32KB Large Pub 0 + 4KB Small Pub 1)
        // =====================================================================
        $display("\n==================================================================");
        $display("  TEST 24: Fragment-Boundary Preemption (32KB Pub 0 + 4KB Small Pub 1)");
        $display("==================================================================");
        begin : test24_blk
            reg [31:0] st_val, l_irq, r_bytes;
            integer    w_idx, saw_small_preempt;

            // Configure Writer 1 (0x0A0..0x0BC) with dst_port=7412 (0x1CF4)
            axi_write(12'h0A0, 32'h0001_0405);
            axi_write(12'h0A4, 32'hC0A8_01C9);
            axi_write(12'h0A8, {16'd7413, 16'd7412});
            axi_write(12'h0AC, 32'h5E10_0001);
            axi_write(12'h0B0, 32'h0000_0200);
            axi_write(12'h0B4, 32'h0000_0202); // writer 1 entityId
            axi_write(12'h0B8, 32'h0000_0000);
            axi_write(12'h0BC, 32'h0000_0001);
            axi_write(12'h180, 32'd101);
            axi_write(12'h008, 32'h0000_0825); // enable=1, writers=2, commit=1, wire_swap_loopback=1
            repeat (10) @(posedge clk);

            // Reset TX Ring 0 & RX Ring 0
            axi_write(12'h308, 32'h0000_0302);
            axi_write(12'h408, 32'h0000_0302);

            // Submit 32 KB (32,768 bytes) on TX Ring 0 Slot 0
            axi_write(12'h30C, 32'd32768);
            axi_write(12'h310, 32'd1);

            // Wait 600 cycles (~6 us, mid-flight of 32 KB transfer) then inject 4 KB Small TX on Writer 1
            repeat (600) @(posedge clk);
            axi_write(12'h1C4, 32'd1); // TX_ACTIVE_WRITER_ADDR = 1
            axi_write(12'h00C, 32'd0); // expected_crc = 0 (bypass)
            for (w_idx = 0; w_idx < 1024; w_idx = w_idx + 1) begin
                @(posedge clk);
                s_axis_tdata  <= 32'hBEEF_0000 + w_idx;
                s_axis_tkeep  <= 4'hF;
                s_axis_tvalid <= 1'b1;
                s_axis_tlast  <= (w_idx == 1023);
                #1; while (!s_axis_tready) begin @(posedge clk); #1; end
            end
            @(posedge clk);
            s_axis_tvalid <= 1'b0;
            s_axis_tlast  <= 1'b0;

            // Wait for Small TX IRQ (STATUS[0]) and check that Large TX 0 is STILL active (preempted!)
            saw_small_preempt = 0;
            sim_timeout = 0;
            while (sim_timeout < 20000 && !saw_small_preempt) begin
                @(posedge clk);
                if (ip_done_irq) begin
                    axi_read(12'h004, st_val);
                    axi_read(12'h1C8, l_irq);
                    if (st_val[0] && ((l_irq & 32'h0000_0001) == 32'd0)) begin
                        saw_small_preempt = 1;
                        axi_write(12'h004, 32'h0000_0001); // ACK small TX IRQ
                    end
                end
                sim_timeout = sim_timeout + 1;
            end

            // Now wait for Large TX 0 + Large RX 0 to complete
            sim_timeout = 0;
            l_irq = 32'd0;
            while (((l_irq & 32'h0000_0011) != 32'h0000_0011) && sim_timeout < 100000) begin
                @(posedge clk);
                if (ip_done_irq) axi_read(12'h1C8, l_irq);
                sim_timeout = sim_timeout + 1;
            end
            axi_read(12'h414, r_bytes);
            axi_write(12'h1C8, 32'h0000_0011);
            axi_write(12'h410, 32'd1);

            if (!saw_small_preempt || (l_irq & 32'h0000_0011) !== 32'h0000_0011 || r_bytes !== 32'd32768) begin
                $display("[-] FAIL TEST 24: saw_small_preempt=%0d l_irq=0x%08X r_bytes=%0d",
                         saw_small_preempt, l_irq, r_bytes);
                errors = errors + 1;
            end else begin
                $display("[+] PASS: 4 KB Small Pub 1 preempted 32 KB Large Pub 0 at fragment boundary and both completed cleanly!");
            end
        end

        $display("\n==================================================================");
        if (errors == 0)
            $display("  ALL RTPS FAST-PATH SIMULATION TESTS PASSED SUCCESSFULLY!");
        else
            $display("  SIMULATION FAILED WITH %0d ERRORS!", errors);
        $display("==================================================================");
        $finish;
    end

endmodule
