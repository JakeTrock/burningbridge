// BurningBridge Top-Level FPGA RTL (ICE40UP5K-SG48ITR on fw_phy_integrated)
// Full Standalone IEEE 1394a Cycle Master + ImmReq Auto-Ack + Async Mailboxes + 64 KiB SPRAM HDV Streamer
`default_nettype none

module top_burningbridge (
    // 49.152 MHz Global Clock from TSB41AB2 SYSCLK (U3 Pin 35 IOT_46B_G0)
    input  wire       pmod_sclk,

    // TSB41AB2 PHY-Link Bus
    inout  wire       pmod_ctl0,
    inout  wire       pmod_ctl1,
    inout  wire       pmod_d0,
    inout  wire       pmod_d1,
    inout  wire       pmod_d2,
    inout  wire       pmod_d3,
    inout  wire       pmod_d4,
    inout  wire       pmod_d5,
    inout  wire       pmod_d6,
    inout  wire       pmod_d7,
    output wire       lreq,
    input  wire       lps,
    input  wire       linkon,
    input  wire       cna,
    output wire       phy_reset_n,

    // CH32V307VCT6 8-Bit FSMC Bus
    inout  wire       fsmc_d0,
    inout  wire       fsmc_d1,
    inout  wire       fsmc_d2,
    inout  wire       fsmc_d3,
    inout  wire       fsmc_d4,
    inout  wire       fsmc_d5,
    inout  wire       fsmc_d6,
    inout  wire       fsmc_d7,
    input  wire       fsmc_noe,
    input  wire       fsmc_nwe,
    input  wire       fsmc_ne1,
    input  wire       fsmc_a16,

    // Status & Interrupt
    output wire       fpga_irq,
    output wire       fpga_act,
    output wire       fpga_act2
);
    // Internal power-on reset generator (16 clocks after configuration)
    reg [3:0] por_cnt = 4'd0;
    wire      rst_n   = &por_cnt;
    always @(posedge pmod_sclk) begin
        if (!rst_n)
            por_cnt <= por_cnt + 4'd1;
    end

    // Bidirectional PHY-Link bus buffers via native Lattice SB_IO (TI big-endian: CTL0=MSB, D0=MSB)
    wire [1:0] ctl_in;
    wire [1:0] ctl_out;
    wire       ctl_oe;
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_ctl0 (.PACKAGE_PIN(pmod_ctl0), .OUTPUT_ENABLE(ctl_oe), .D_OUT_0(ctl_out[1]), .D_IN_0(ctl_in[1]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_ctl1 (.PACKAGE_PIN(pmod_ctl1), .OUTPUT_ENABLE(ctl_oe), .D_OUT_0(ctl_out[0]), .D_IN_0(ctl_in[0]));

    wire [7:0] d_in;
    wire [7:0] d_out;
    wire       d_oe;
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_d0 (.PACKAGE_PIN(pmod_d0), .OUTPUT_ENABLE(d_oe), .D_OUT_0(d_out[7]), .D_IN_0(d_in[7]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_d1 (.PACKAGE_PIN(pmod_d1), .OUTPUT_ENABLE(d_oe), .D_OUT_0(d_out[6]), .D_IN_0(d_in[6]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_d2 (.PACKAGE_PIN(pmod_d2), .OUTPUT_ENABLE(d_oe), .D_OUT_0(d_out[5]), .D_IN_0(d_in[5]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_d3 (.PACKAGE_PIN(pmod_d3), .OUTPUT_ENABLE(d_oe), .D_OUT_0(d_out[4]), .D_IN_0(d_in[4]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_d4 (.PACKAGE_PIN(pmod_d4), .OUTPUT_ENABLE(d_oe), .D_OUT_0(d_out[3]), .D_IN_0(d_in[3]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_d5 (.PACKAGE_PIN(pmod_d5), .OUTPUT_ENABLE(d_oe), .D_OUT_0(d_out[2]), .D_IN_0(d_in[2]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_d6 (.PACKAGE_PIN(pmod_d6), .OUTPUT_ENABLE(d_oe), .D_OUT_0(d_out[1]), .D_IN_0(d_in[1]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_d7 (.PACKAGE_PIN(pmod_d7), .OUTPUT_ENABLE(d_oe), .D_OUT_0(d_out[0]), .D_IN_0(d_in[0]));

    // Bidirectional FSMC data bus buffers via native Lattice SB_IO
    wire [7:0] fsmc_d_in;
    wire [7:0] fsmc_d_out;
    wire       fsmc_d_oe;
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_fd0 (.PACKAGE_PIN(fsmc_d0), .OUTPUT_ENABLE(fsmc_d_oe), .D_OUT_0(fsmc_d_out[0]), .D_IN_0(fsmc_d_in[0]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_fd1 (.PACKAGE_PIN(fsmc_d1), .OUTPUT_ENABLE(fsmc_d_oe), .D_OUT_0(fsmc_d_out[1]), .D_IN_0(fsmc_d_in[1]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_fd2 (.PACKAGE_PIN(fsmc_d2), .OUTPUT_ENABLE(fsmc_d_oe), .D_OUT_0(fsmc_d_out[2]), .D_IN_0(fsmc_d_in[2]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_fd3 (.PACKAGE_PIN(fsmc_d3), .OUTPUT_ENABLE(fsmc_d_oe), .D_OUT_0(fsmc_d_out[3]), .D_IN_0(fsmc_d_in[3]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_fd4 (.PACKAGE_PIN(fsmc_d4), .OUTPUT_ENABLE(fsmc_d_oe), .D_OUT_0(fsmc_d_out[4]), .D_IN_0(fsmc_d_in[4]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_fd5 (.PACKAGE_PIN(fsmc_d5), .OUTPUT_ENABLE(fsmc_d_oe), .D_OUT_0(fsmc_d_out[5]), .D_IN_0(fsmc_d_in[5]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_fd6 (.PACKAGE_PIN(fsmc_d6), .OUTPUT_ENABLE(fsmc_d_oe), .D_OUT_0(fsmc_d_out[6]), .D_IN_0(fsmc_d_in[6]));
    SB_IO #(.PIN_TYPE(6'b1010_01)) io_fd7 (.PACKAGE_PIN(fsmc_d7), .OUTPUT_ENABLE(fsmc_d_oe), .D_OUT_0(fsmc_d_out[7]), .D_IN_0(fsmc_d_in[7]));

    // Interconnect wires
    wire        lreq_start;
    wire [4:0]  lreq_len;
    wire [23:0] lreq_frame;
    wire        lreq_busy;
    wire        phy_stat_valid;
    wire [3:0]  phy_reg_addr;
    wire [7:0]  phy_reg_data;
    wire        bus_reset_seen;

    wire        rx_active;
    wire        rx_byte_valid;
    wire [7:0]  rx_byte;
    wire        rx_eop;
    wire [1:0]  rx_last_speed;

    wire        ack_imm_req;
    wire        ack_tx_req;
    wire        ack_cancel;
    wire [7:0]  ack_tx_byte;
    wire        ack_tx_done;
    wire        pkt_accept;
    wire        async_pkt_accept;
    wire        async_mbox_busy;

    wire        tx_start;
    wire        tx_is_pri;
    wire [1:0]  tx_speed;
    wire [6:0]  tx_len;
    wire [5:0]  tx_rd_idx;
    wire [7:0]  tx_rd_byte;
    wire        tx_busy;
    wire        tx_done;

    wire [31:0] crc_reg;
    wire [31:0] crc_inv;
    wire        crc_raw_ok;
    wire        crc_reseed;
    wire        crc_ok_at_eop;

    wire [31:0] cycle_time;
    wire        cycle_tick_8khz;
    wire        fifo_clr;
    wire        hdv_filter_en;
    wire        rx_full;
    wire        rx_empty;
    wire [15:0] rx_count;
    wire        rx_rd_en;
    wire [7:0]  rx_rd_data;

    wire [15:0] local_node_id;
    wire        auto_ack_en;
    wire        phy_rst_req;
    wire [1:0]  port_io_mask;

    wire        fpga_irq_raw;
    reg         fpga_irq_r  = 1'b0;
    reg         fpga_act_r  = 1'b0;
    reg         fpga_act2_r = 1'b0;
    reg [21:0]  act1_cnt    = 22'd0;
    reg [21:0]  act2_cnt    = 22'd0;
    wire        pkt_io_act  = rx_active | tx_busy;
    wire        p1_io_act   = pkt_io_act & port_io_mask[0];
    wire        p2_io_act   = pkt_io_act & port_io_mask[1];
    always @(posedge pmod_sclk) begin
        if (!rst_n) begin
            fpga_irq_r  <= 1'b0;
            fpga_act_r  <= 1'b0;
            fpga_act2_r <= 1'b0;
            act1_cnt    <= 22'd0;
            act2_cnt    <= 22'd0;
        end else begin
            fpga_irq_r <= fpga_irq_raw;
            if (act1_cnt != 22'd0)
                act1_cnt <= act1_cnt - 22'd1;
            else if (p1_io_act)
                act1_cnt <= 22'h3F_FFFF;
            fpga_act_r <= (act1_cnt != 22'd0) ? act1_cnt[21] : p1_io_act;

            if (act2_cnt != 22'd0)
                act2_cnt <= act2_cnt - 22'd1;
            else if (p2_io_act)
                act2_cnt <= 22'h3F_FFFF;
            fpga_act2_r <= (act2_cnt != 22'd0) ? act2_cnt[21] : p2_io_act;
        end
    end

    assign phy_reset_n = rst_n & ~phy_rst_req;
    assign fpga_irq    = fpga_irq_r;
    assign fpga_act    = fpga_act_r;
    assign fpga_act2   = fpga_act2_r;

    phy_link_if u_phy_link (
        .sclk           (pmod_sclk),
        .rst_n          (rst_n),
        .ctl_in         (ctl_in),
        .ctl_out        (ctl_out),
        .ctl_oe         (ctl_oe),
        .d_in           (d_in),
        .d_out          (d_out),
        .d_oe           (d_oe),
        .lreq           (lreq),
        .lreq_start     (lreq_start),
        .lreq_len       (lreq_len),
        .lreq_frame     (lreq_frame),
        .lreq_busy      (lreq_busy),
        .phy_stat_valid (phy_stat_valid),
        .phy_reg_addr   (phy_reg_addr),
        .phy_reg_data   (phy_reg_data),
        .bus_reset_seen (bus_reset_seen),
        .rx_active      (rx_active),
        .rx_byte_valid  (rx_byte_valid),
        .rx_byte        (rx_byte),
        .rx_eop         (rx_eop),
        .rx_last_speed  (rx_last_speed),
        .ack_imm_req    (ack_imm_req),
        .ack_tx_req     (ack_tx_req),
        .ack_cancel     (ack_cancel),
        .ack_tx_byte    (ack_tx_byte),
        .ack_tx_done    (ack_tx_done),
        .tx_start       (tx_start),
        .tx_is_pri      (tx_is_pri),
        .tx_speed       (tx_speed),
        .tx_len         (tx_len),
        .tx_rd_idx      (tx_rd_idx),
        .tx_rd_byte     (tx_rd_byte),
        .tx_busy        (tx_busy),
        .tx_done        (tx_done)
    );

    crc32_ieee1394 u_crc32 (
        .clk      (pmod_sclk),
        .init     (!rx_active && !rx_eop),
        .reseed   (crc_reseed),
        .en       (rx_byte_valid),
        .data_in  (rx_byte),
        .crc_reg  (crc_reg),
        .crc_inv  (crc_inv),
        .crc_ok   (crc_raw_ok)
    );

    auto_ack_fsm u_auto_ack (
        .sclk             (pmod_sclk),
        .rst_n            (rst_n),
        .auto_ack_en      (auto_ack_en),
        .local_node_id    (local_node_id),
        .async_mbox_busy  (async_mbox_busy),
        .rx_active        (rx_active),
        .rx_byte_valid    (rx_byte_valid),
        .rx_byte          (rx_byte),
        .rx_eop           (rx_eop),
        .crc_ok           (crc_raw_ok),
        .crc_reseed       (crc_reseed),
        .pkt_crc_ok       (crc_ok_at_eop),
        .ack_imm_req      (ack_imm_req),
        .ack_tx_req       (ack_tx_req),
        .ack_cancel       (ack_cancel),
        .ack_tx_byte      (ack_tx_byte),
        .pkt_accept       (pkt_accept),
        .async_pkt_accept (async_pkt_accept)
    );

    // 1-stage midpoint pipeline register from PHY-Link (top of die y=31) to SPRAM FIFO (bottom of die y=0)
    reg       fifo_rx_act;
    reg       fifo_rx_bv;
    reg [7:0] fifo_rx_byte;
    reg       fifo_rx_eop;
    reg       fifo_crc_ok;
    always @(posedge pmod_sclk or negedge rst_n) begin
        if (!rst_n) begin
            fifo_rx_act  <= 1'b0;
            fifo_rx_bv   <= 1'b0;
            fifo_rx_byte <= 8'h00;
            fifo_rx_eop  <= 1'b0;
            fifo_crc_ok  <= 1'b0;
        end else begin
            fifo_rx_act  <= rx_active;
            fifo_rx_bv   <= rx_byte_valid;
            fifo_rx_byte <= rx_byte;
            fifo_rx_eop  <= rx_eop;
            fifo_crc_ok  <= crc_ok_at_eop;
        end
    end

    spram_packet_fifo u_fifo (
        .sclk            (pmod_sclk),
        .rst_n           (rst_n),
        .fifo_clr        (fifo_clr),
        .hdv_filter_en   (hdv_filter_en),
        .cycle_time      (cycle_time),
        .cycle_tick_8khz (cycle_tick_8khz),
        .rx_active       (fifo_rx_act),
        .rx_byte_valid   (fifo_rx_bv),
        .rx_byte         (fifo_rx_byte),
        .rx_eop          (fifo_rx_eop),
        .crc_ok_at_eop   (fifo_crc_ok),
        .rx_full         (rx_full),
        .rx_empty        (rx_empty),
        .rx_count        (rx_count),
        .rx_rd_en        (rx_rd_en),
        .rx_rd_data      (rx_rd_data)
    );

    fsmc_slave_if u_fsmc (
        .sclk             (pmod_sclk),
        .rst_n            (rst_n),
        .fsmc_ne1         (fsmc_ne1),
        .fsmc_noe         (fsmc_noe),
        .fsmc_nwe         (fsmc_nwe),
        .fsmc_a16         (fsmc_a16),
        .fsmc_d_in        (fsmc_d_in),
        .fsmc_d_out       (fsmc_d_out),
        .fsmc_d_oe        (fsmc_d_oe),
        .lps              (lps),
        .linkon           (linkon),
        .cna              (cna),
        .bus_reset_seen   (bus_reset_seen),
        .lreq_busy        (lreq_busy),
        .phy_stat_valid   (phy_stat_valid),
        .phy_reg_addr     (phy_reg_addr),
        .phy_reg_data     (phy_reg_data),
        .cycle_time       (cycle_time),
        .cycle_tick_8khz  (cycle_tick_8khz),
        .rx_count         (rx_count),
        .rx_empty         (rx_empty),
        .rx_active        (rx_active),
        .rx_byte_valid    (rx_byte_valid),
        .rx_byte          (rx_byte),
        .rx_eop           (rx_eop),
        .crc_ok_at_eop    (crc_ok_at_eop),
        .rx_last_speed    (rx_last_speed),
        .async_pkt_accept (async_pkt_accept),
        .local_node_id    (local_node_id),
        .auto_ack_en      (auto_ack_en),
        .hdv_filter_en    (hdv_filter_en),
        .fifo_clr         (fifo_clr),
        .phy_rst_req      (phy_rst_req),
        .port_io_mask     (port_io_mask),
        .async_mbox_busy  (async_mbox_busy),
        .lreq_start       (lreq_start),
        .lreq_len         (lreq_len),
        .lreq_frame       (lreq_frame),
        .tx_start         (tx_start),
        .tx_is_pri        (tx_is_pri),
        .tx_speed         (tx_speed),
        .tx_len           (tx_len),
        .tx_rd_idx        (tx_rd_idx),
        .tx_rd_byte       (tx_rd_byte),
        .tx_busy          (tx_busy),
        .rx_rd_en         (rx_rd_en),
        .rx_rd_data       (rx_rd_data),
        .fpga_irq         (fpga_irq_raw)
    );
endmodule
