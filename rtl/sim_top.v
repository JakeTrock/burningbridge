// CXXRTL-clean simulation wrapper + behavioral SB_SPRAM256KA & SB_IO models for top_burningbridge
`default_nettype none

module SB_SPRAM256KA (
    input  wire [13:0] ADDRESS,
    input  wire [15:0] DATAIN,
    input  wire [3:0]  MASKWREN,
    input  wire        WREN,
    input  wire        CHIPSELECT,
    input  wire        CLOCK,
    input  wire        STANDBY,
    input  wire        SLEEP,
    input  wire        POWEROFF,
    output reg  [15:0] DATAOUT
);
    reg [15:0] mem [0:16383];
    always @(posedge CLOCK) begin
        if (CHIPSELECT && WREN) begin
            if (MASKWREN[0]) mem[ADDRESS][3:0]   <= DATAIN[3:0];
            if (MASKWREN[1]) mem[ADDRESS][7:4]   <= DATAIN[7:4];
            if (MASKWREN[2]) mem[ADDRESS][11:8]  <= DATAIN[11:8];
            if (MASKWREN[3]) mem[ADDRESS][15:12] <= DATAIN[15:12];
        end
        if (CHIPSELECT && !WREN)
            DATAOUT <= mem[ADDRESS];
    end
endmodule

// Sim wrapper that intercepts bidirectional buses cleanly for CXXRTL (no tri-state resolution needed)
module sim_top (
    input  wire       pmod_sclk,
    input  wire [1:0] phy_ctl_drv,
    input  wire       phy_ctl_en,
    output wire [1:0] link_ctl_out,
    output wire       link_ctl_oe,
    input  wire [7:0] phy_d_drv,
    input  wire       phy_d_en,
    output wire [7:0] link_d_out,
    output wire       link_d_oe,
    output wire       lreq,
    input  wire       lps,
    input  wire       linkon,
    input  wire       cna,
    output wire       phy_reset_n,

    input  wire [7:0] fsmc_drv,
    output wire [7:0] fsmc_bus_out,
    output wire       fsmc_bus_oe,
    input  wire       fsmc_noe,
    input  wire       fsmc_nwe,
    input  wire       fsmc_ne1,
    input  wire       fsmc_a16,

    output wire       fpga_irq,
    output wire       fpga_act,
    output wire       fpga_act2
);
    // Power-on reset matching top_burningbridge.v
    reg [3:0] por_cnt = 4'd0;
    wire      rst_n   = &por_cnt;
    always @(posedge pmod_sclk) begin
        if (!rst_n)
            por_cnt <= por_cnt + 4'd1;
    end

    wire [1:0] ctl_in = link_ctl_oe ? link_ctl_out : (phy_ctl_en ? phy_ctl_drv : 2'b00);
    wire [7:0] d_in   = link_d_oe   ? link_d_out   : (phy_d_en   ? phy_d_drv   : 8'h00);
    wire [7:0] fd_in  = fsmc_bus_oe ? fsmc_bus_out : fsmc_drv;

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
        .sclk(pmod_sclk), .rst_n(rst_n),
        .ctl_in(ctl_in), .ctl_out(link_ctl_out), .ctl_oe(link_ctl_oe),
        .d_in(d_in), .d_out(link_d_out), .d_oe(link_d_oe),
        .lreq(lreq), .lreq_start(lreq_start), .lreq_len(lreq_len), .lreq_frame(lreq_frame), .lreq_busy(lreq_busy),
        .phy_stat_valid(phy_stat_valid), .phy_reg_addr(phy_reg_addr), .phy_reg_data(phy_reg_data), .bus_reset_seen(bus_reset_seen),
        .rx_active(rx_active), .rx_byte_valid(rx_byte_valid), .rx_byte(rx_byte), .rx_eop(rx_eop), .rx_last_speed(rx_last_speed),
        .ack_imm_req(ack_imm_req), .ack_tx_req(ack_tx_req), .ack_cancel(ack_cancel), .ack_tx_byte(ack_tx_byte), .ack_tx_done(ack_tx_done),
        .tx_start(tx_start), .tx_is_pri(tx_is_pri), .tx_speed(tx_speed), .tx_len(tx_len),
        .tx_rd_idx(tx_rd_idx), .tx_rd_byte(tx_rd_byte), .tx_busy(tx_busy), .tx_done(tx_done)
    );

    crc32_ieee1394 u_crc32 (
        .clk(pmod_sclk), .init(!rx_active && !rx_eop), .reseed(crc_reseed), .en(rx_byte_valid), .data_in(rx_byte),
        .crc_reg(crc_reg), .crc_inv(crc_inv), .crc_ok(crc_raw_ok)
    );

    auto_ack_fsm u_auto_ack (
        .sclk(pmod_sclk), .rst_n(rst_n), .auto_ack_en(auto_ack_en), .local_node_id(local_node_id), .async_mbox_busy(async_mbox_busy),
        .rx_active(rx_active), .rx_byte_valid(rx_byte_valid), .rx_byte(rx_byte), .rx_eop(rx_eop),
        .crc_ok(crc_raw_ok), .crc_reseed(crc_reseed), .pkt_crc_ok(crc_ok_at_eop),
        .ack_imm_req(ack_imm_req), .ack_tx_req(ack_tx_req), .ack_cancel(ack_cancel), .ack_tx_byte(ack_tx_byte),
        .pkt_accept(pkt_accept), .async_pkt_accept(async_pkt_accept)
    );

    reg fifo_rx_act, fifo_rx_bv, fifo_rx_eop, fifo_crc_ok;
    reg [7:0] fifo_rx_byte;
    always @(posedge pmod_sclk or negedge rst_n) begin
        if (!rst_n) begin
            fifo_rx_act <= 1'b0; fifo_rx_bv <= 1'b0; fifo_rx_byte <= 8'h00; fifo_rx_eop <= 1'b0; fifo_crc_ok <= 1'b0;
        end else begin
            fifo_rx_act <= rx_active; fifo_rx_bv <= rx_byte_valid; fifo_rx_byte <= rx_byte; fifo_rx_eop <= rx_eop; fifo_crc_ok <= crc_ok_at_eop;
        end
    end

    spram_packet_fifo u_fifo (
        .sclk(pmod_sclk), .rst_n(rst_n), .fifo_clr(fifo_clr), .hdv_filter_en(hdv_filter_en),
        .cycle_time(cycle_time), .cycle_tick_8khz(cycle_tick_8khz),
        .rx_active(fifo_rx_act), .rx_byte_valid(fifo_rx_bv), .rx_byte(fifo_rx_byte), .rx_eop(fifo_rx_eop), .crc_ok_at_eop(fifo_crc_ok),
        .rx_full(rx_full), .rx_empty(rx_empty), .rx_count(rx_count), .rx_rd_en(rx_rd_en), .rx_rd_data(rx_rd_data)
    );

    fsmc_slave_if u_fsmc (
        .sclk(pmod_sclk), .rst_n(rst_n),
        .fsmc_ne1(fsmc_ne1), .fsmc_noe(fsmc_noe), .fsmc_nwe(fsmc_nwe), .fsmc_a16(fsmc_a16),
        .fsmc_d_in(fd_in), .fsmc_d_out(fsmc_bus_out), .fsmc_d_oe(fsmc_bus_oe),
        .lps(lps), .linkon(linkon), .cna(cna), .bus_reset_seen(bus_reset_seen), .lreq_busy(lreq_busy),
        .phy_stat_valid(phy_stat_valid), .phy_reg_addr(phy_reg_addr), .phy_reg_data(phy_reg_data),
        .cycle_time(cycle_time), .cycle_tick_8khz(cycle_tick_8khz), .rx_count(rx_count), .rx_empty(rx_empty),
        .rx_active(rx_active), .rx_byte_valid(rx_byte_valid), .rx_byte(rx_byte), .rx_eop(rx_eop), .crc_ok_at_eop(crc_ok_at_eop), .rx_last_speed(rx_last_speed),
        .async_pkt_accept(async_pkt_accept), .local_node_id(local_node_id), .auto_ack_en(auto_ack_en), .hdv_filter_en(hdv_filter_en),
        .fifo_clr(fifo_clr), .phy_rst_req(phy_rst_req), .port_io_mask(port_io_mask), .async_mbox_busy(async_mbox_busy),
        .lreq_start(lreq_start), .lreq_len(lreq_len), .lreq_frame(lreq_frame),
        .tx_start(tx_start), .tx_is_pri(tx_is_pri), .tx_speed(tx_speed), .tx_len(tx_len),
        .tx_rd_idx(tx_rd_idx), .tx_rd_byte(tx_rd_byte), .tx_busy(tx_busy),
        .rx_rd_en(rx_rd_en), .rx_rd_data(rx_rd_data), .fpga_irq(fpga_irq_raw)
    );
endmodule
