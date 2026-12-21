// CH32V307VCT6 8-Bit Asynchronous FSMC Slave Interface + Hardware 8 kHz Cycle Master + Async Mailboxes
//   A16 == 0 (0x6000_0000): Indexed CSR / Status / CYCLE_TIME / Counters / LREQ / Async RX & TX Mailboxes
//   A16 == 1 (0x6001_0000): 64 KiB SPRAM Packet FIFO FWFT burst read port
`default_nettype none

module fsmc_slave_if (
    input  wire        sclk,
    input  wire        rst_n,

    // FSMC pins from CH32V307VCT6
    input  wire        fsmc_ne1,
    input  wire        fsmc_noe,
    input  wire        fsmc_nwe,
    input  wire        fsmc_a16,
    input  wire [7:0]  fsmc_d_in,
    output wire [7:0]  fsmc_d_out,
    output wire        fsmc_d_oe,

    // CSR / Status inputs
    input  wire        lps,
    input  wire        linkon,
    input  wire        cna,
    input  wire        bus_reset_seen,
    input  wire        lreq_busy,
    input  wire        phy_stat_valid,
    input  wire [3:0]  phy_reg_addr,
    input  wire [7:0]  phy_reg_data,
    input  wire [31:0] cycle_time,
    input  wire        cycle_tick_8khz,
    input  wire [15:0] rx_count,
    input  wire        rx_empty,

    // Packet RX & Wire-speed benchmark inputs (49.152 MHz domain)
    input  wire        rx_active,
    input  wire        rx_byte_valid,
    input  wire [7:0]  rx_byte,
    input  wire        rx_eop,
    input  wire        crc_ok_at_eop,
    input  wire [1:0]  rx_last_speed,
    input  wire        async_pkt_accept,

    // CSR / Control outputs
    output reg  [15:0] local_node_id,
    output reg         auto_ack_en,
    output reg         hdv_filter_en,
    output reg         fifo_clr,
    output reg         phy_rst_req,
    output reg  [1:0]  port_io_mask,
    output wire        async_mbox_busy,

    // PHY Register LREQ outputs
    output reg         lreq_start,
    output reg  [4:0]  lreq_len,
    output reg  [23:0] lreq_frame,

    // General Packet TX outputs (to phy_link_if)
    output reg         tx_start,
    output reg         tx_is_pri,
    output reg  [1:0]  tx_speed,
    output reg  [6:0]  tx_len,
    input  wire [5:0]  tx_rd_idx,
    output wire [7:0]  tx_rd_byte,
    input  wire        tx_busy,

    // FWFT FIFO Read Interface
    output wire        rx_rd_en,
    input  wire [7:0]  rx_rd_data,

    // Interrupt to CH32V307 PA0
    output wire        fpga_irq
);
    assign fsmc_d_oe = (!fsmc_ne1 && !fsmc_noe);
    assign fpga_irq  = !rx_empty || async_rx_rdy;

    reg [2:0] rd_sync, wr_sync;
    reg [1:0] a16_sync;
    reg [7:0] din_latch;

    wire rd_active = (!fsmc_ne1 && !fsmc_noe);
    wire wr_active = (!fsmc_ne1 && !fsmc_nwe);

    // FWFT pop occurs on RISING edge (end) of FSMC read strobe so rx_rd_data is 100% stable while NOE=0
    wire rd_end_pulse = (rd_sync[2:1] == 2'b10);
    assign rx_rd_en   = rd_end_pulse && a16_sync[1];
    wire wr_pulse_raw = (wr_sync[2:1] == 2'b01);
    reg        wr_cmd_vld;
    reg [7:0]  wr_cmd_dat;
    reg        wr_is_e_grp;
    reg        wr_is_3_grp;

    reg [3:0]  last_phy_addr;
    reg [7:0]  last_phy_data;
    reg        phy_stat_fresh;
    reg        bus_rst_latched;
    reg        prev_phy_bus_rst;
    reg [3:0]  pend_wr_reg;
    reg [7:0]  csr_idx;

    // Multi-byte command state: 0=none, 1=WrReg data, 2=Set node_id, 3=Push TX byte
    reg [1:0]  cmd_wait;

    // 64-Byte Async RX Mailbox (Synchronous Block RAM -> SB_RAM40_4K)
    (* ram_style = "block" *) reg [7:0] async_rx_buf [0:63];
    reg [7:0]  async_rx_rdata;
    reg [7:0]  async_rx_rdata_q;
    reg [7:0]  csr_lo_q;
    reg [7:0]  csr_hi_q;
    reg [7:0]  status_csr_q;
    reg [7:0]  ctrl_csr_q;
    reg        csr_idx_mbox_q;
    reg        csr_idx_hi_q;
    reg        async_rx_we;
    reg [5:0]  async_rx_waddr;
    reg [7:0]  async_rx_wdata;
    reg [6:0]  async_cap_ptr;
    reg [7:0]  async_rx_len;
    reg        async_rx_rdy;
    reg        in_rx_pkt;
    assign async_mbox_busy = async_rx_rdy;

    always @(posedge sclk) begin
        if (async_rx_we)
            async_rx_buf[async_rx_waddr] <= async_rx_wdata;
        async_rx_rdata   <= async_rx_buf[csr_idx[5:0]];
        async_rx_rdata_q <= async_rx_rdata;
    end

    // 64-Byte Async TX Buffer (Synchronous Block RAM -> SB_RAM40_4K) + Hardware 8 kHz Cycle Master
    (* ram_style = "block" *) reg [7:0] async_tx_buf [0:63];
    reg [7:0]  async_tx_rdata;
    wire       async_tx_we = (wr_cmd_vld && cmd_wait == 2'd3 && tx_wr_ptr < 7'd64);
    reg [6:0]  tx_wr_ptr;
    reg        user_tx_pend;
    reg [1:0]  user_tx_spd;

    always @(posedge sclk) begin
        if (async_tx_we)
            async_tx_buf[tx_wr_ptr[5:0]] <= wr_cmd_dat;
        async_tx_rdata <= async_tx_buf[tx_rd_idx];
    end

    reg        cm_en;
    reg        cm_pend;
    reg [3:0]  cm_byte_idx;
    reg [2:0]  cm_bit_sub;
    reg        cm_crc_done;
    reg [7:0]  cm_cur_byte;
    reg [31:0] cm_crc_lfsr;
    reg        cm_prep;
    reg [31:0] cm_ct_lat;
    reg [31:0] cm_crc_lat;
    reg [15:0] cm_tx_cnt;
    reg        tx_sel_cm;
    reg        link_idle_q;

    wire cm_lfsr_fb = cm_crc_lfsr[31] ^ cm_cur_byte[7];
    reg [7:0] cm_next_hdr_byte;
    always @(*) begin
        case (cm_byte_idx)
            4'd0:    cm_next_hdr_byte = 8'hFF; // byte 1 (byte 0 = 0xFF preloaded)
            4'd1:    cm_next_hdr_byte = 8'h00;
            4'd2:    cm_next_hdr_byte = 8'h8F;
            4'd3:    cm_next_hdr_byte = local_node_id[15:8];
            4'd4:    cm_next_hdr_byte = local_node_id[7:0];
            4'd5:    cm_next_hdr_byte = 8'hFF;
            4'd6:    cm_next_hdr_byte = 8'hFF;
            4'd7:    cm_next_hdr_byte = 8'hF0;
            4'd8:    cm_next_hdr_byte = 8'h00;
            4'd9:    cm_next_hdr_byte = 8'h02;
            4'd10:   cm_next_hdr_byte = 8'h00;
            4'd11:   cm_next_hdr_byte = cm_ct_lat[31:24];
            4'd12:   cm_next_hdr_byte = cm_ct_lat[23:16];
            4'd13:   cm_next_hdr_byte = cm_ct_lat[15:8];
            default: cm_next_hdr_byte = cm_ct_lat[7:0];
        endcase
    end

    // Registered TX byte mux (1-clock synchronous read latency matching async_tx_rdata)
    reg [7:0] cm_tx_rdata;
    always @(posedge sclk) begin
        case (tx_rd_idx)
            6'd0:    cm_tx_rdata <= 8'hFF;
            6'd1:    cm_tx_rdata <= 8'hFF;
            6'd2:    cm_tx_rdata <= 8'h00;
            6'd3:    cm_tx_rdata <= 8'h8F;
            6'd4:    cm_tx_rdata <= local_node_id[15:8];
            6'd5:    cm_tx_rdata <= local_node_id[7:0];
            6'd6:    cm_tx_rdata <= 8'hFF;
            6'd7:    cm_tx_rdata <= 8'hFF;
            6'd8:    cm_tx_rdata <= 8'hF0;
            6'd9:    cm_tx_rdata <= 8'h00;
            6'd10:   cm_tx_rdata <= 8'h02;
            6'd11:   cm_tx_rdata <= 8'h00;
            6'd12:   cm_tx_rdata <= cm_ct_lat[31:24];
            6'd13:   cm_tx_rdata <= cm_ct_lat[23:16];
            6'd14:   cm_tx_rdata <= cm_ct_lat[15:8];
            6'd15:   cm_tx_rdata <= cm_ct_lat[7:0];
            6'd16:   cm_tx_rdata <= cm_crc_lat[31:24];
            6'd17:   cm_tx_rdata <= cm_crc_lat[23:16];
            6'd18:   cm_tx_rdata <= cm_crc_lat[15:8];
            default: cm_tx_rdata <= cm_crc_lat[7:0];
        endcase
    end
    assign tx_rd_byte = tx_sel_cm ? cm_tx_rdata : async_tx_rdata;

    // 32-bit wire-speed hardware benchmark counters (split 16+16 pipelined for >52 MHz timing closure)
    reg [15:0] hw_bytes_lo, hw_bytes_hi;
    reg [15:0] hw_pkts_lo,  hw_pkts_hi;
    reg [15:0] hw_crc_lo,   hw_crc_hi;
    reg        bytes_cy, pkts_cy, crc_cy;
    reg        pkt_had_bytes;
    reg        rx_bv_q, rx_eop_q, crc_ok_q, clr_cnt_q;

    reg [7:0] csr_rd_out;
    assign fsmc_d_out = fsmc_a16 ? rx_rd_data : csr_rd_out;

    wire user_tx_busy_flag = tx_busy || user_tx_pend || cm_prep;

    always @(*) begin
        async_rx_we    = 1'b0;
        async_rx_waddr = async_cap_ptr[5:0];
        async_rx_wdata = rx_byte;
        if (!async_rx_rdy && rx_byte_valid) begin
            if (!in_rx_pkt) begin
                async_rx_we    = 1'b1;
                async_rx_waddr = 6'd0;
            end else if (async_cap_ptr < 7'd64) begin
                async_rx_we    = 1'b1;
                async_rx_waddr = async_cap_ptr[5:0];
            end
        end
    end

    always @(posedge sclk or negedge rst_n) begin
        if (!rst_n) begin
            rd_sync          <= 3'b000;
            wr_sync          <= 3'b000;
            a16_sync         <= 2'b00;
            din_latch        <= 8'h00;
            wr_cmd_vld       <= 1'b0;
            wr_cmd_dat       <= 8'h00;
            wr_is_e_grp      <= 1'b0;
            wr_is_3_grp      <= 1'b0;
            csr_idx          <= 8'h00;
            csr_rd_out       <= 8'h42;
            csr_lo_q         <= 8'h42;
            csr_hi_q         <= 8'h00;
            status_csr_q     <= 8'h00;
            ctrl_csr_q       <= 8'h00;
            csr_idx_mbox_q   <= 1'b0;
            csr_idx_hi_q     <= 1'b0;
            cmd_wait         <= 2'd0;
            local_node_id    <= 16'hFFC0;
            auto_ack_en      <= 1'b0;
            hdv_filter_en    <= 1'b0;
            fifo_clr         <= 1'b0;
            phy_rst_req      <= 1'b0;
            port_io_mask     <= 2'b11;
            lreq_start       <= 1'b0;
            lreq_len         <= 5'd0;
            lreq_frame       <= 24'd0;
            last_phy_addr    <= 4'd0;
            last_phy_data    <= 8'h00;
            phy_stat_fresh   <= 1'b0;
            bus_rst_latched  <= 1'b0;
            prev_phy_bus_rst <= 1'b0;
            pend_wr_reg      <= 4'd0;
            async_cap_ptr    <= 7'd0;
            async_rx_len     <= 8'd0;
            async_rx_rdy     <= 1'b0;
            in_rx_pkt        <= 1'b0;
            tx_wr_ptr        <= 7'd0;
            user_tx_pend     <= 1'b0;
            user_tx_spd      <= 2'd0;
            cm_en            <= 1'b0;
            cm_pend          <= 1'b0;
            cm_byte_idx      <= 4'd0;
            cm_bit_sub       <= 3'd0;
            cm_crc_done      <= 1'b0;
            cm_cur_byte      <= 8'h00;
            cm_crc_lfsr      <= 32'hFFFF_FFFF;
            cm_prep          <= 1'b0;
            cm_ct_lat        <= 32'd0;
            cm_crc_lat       <= 32'd0;
            cm_tx_cnt        <= 16'd0;
            tx_sel_cm        <= 1'b0;
            link_idle_q      <= 1'b0;
            tx_start         <= 1'b0;
            tx_is_pri        <= 1'b0;
            tx_speed         <= 2'd0;
            tx_len           <= 7'd0;
            hw_bytes_lo      <= 16'd0;
            hw_bytes_hi      <= 16'd0;
            hw_pkts_lo       <= 16'd0;
            hw_pkts_hi       <= 16'd0;
            hw_crc_lo        <= 16'd0;
            hw_crc_hi        <= 16'd0;
            bytes_cy         <= 1'b0;
            pkts_cy          <= 1'b0;
            crc_cy           <= 1'b0;
            pkt_had_bytes    <= 1'b0;
            rx_bv_q          <= 1'b0;
            rx_eop_q         <= 1'b0;
            crc_ok_q         <= 1'b0;
            clr_cnt_q        <= 1'b0;
        end else begin
            rd_sync  <= {rd_sync[1:0], rd_active};
            wr_sync  <= {wr_sync[1:0], wr_active};
            a16_sync <= {a16_sync[0], fsmc_a16};
            if (wr_active)
                din_latch <= fsmc_d_in;
            wr_cmd_vld <= (wr_pulse_raw && !a16_sync[1]);
            if (wr_pulse_raw && !a16_sync[1]) begin
                wr_cmd_dat  <= din_latch;
                wr_is_e_grp <= (din_latch[7:4] == 4'hE);
                wr_is_3_grp <= (din_latch[7:4] == 4'h3);
            end

            lreq_start <= 1'b0;
            tx_start   <= 1'b0;
            fifo_clr   <= 1'b0;

            if (phy_stat_valid) begin
                last_phy_addr  <= phy_reg_addr;
                last_phy_data  <= phy_reg_data;
                phy_stat_fresh <= 1'b1;
            end
            prev_phy_bus_rst <= bus_reset_seen;
            if (bus_reset_seen && !prev_phy_bus_rst)
                bus_rst_latched <= 1'b1;

            // 1. Capture incoming packet into 64-byte Async RX Mailbox until latched
            if (!async_rx_rdy) begin
                if (rx_byte_valid) begin
                    if (!in_rx_pkt) begin
                        in_rx_pkt     <= 1'b1;
                        async_cap_ptr <= 7'd1;
                    end else if (async_cap_ptr < 7'd64) begin
                        async_cap_ptr <= async_cap_ptr + 7'd1;
                    end
                end
                if (rx_eop) begin
                    in_rx_pkt <= 1'b0;
                end
                if (async_pkt_accept) begin
                    async_rx_rdy <= 1'b1;
                    async_rx_len <= {1'b0, async_cap_ptr};
                end
            end else if (rx_eop) begin
                in_rx_pkt <= 1'b0;
            end

            // 2. Hardware 8 kHz Cycle Master & Async TX Scheduler
            link_idle_q <= !tx_busy && !rx_active && !tx_start;
            if (cycle_tick_8khz && cm_en)
                cm_pend <= 1'b1;
            if (!cm_en)
                cm_pend <= 1'b0;

            if (cm_prep) begin
                if (cm_crc_done) begin
                    cm_crc_lat  <= ~cm_crc_lfsr;
                    cm_prep     <= 1'b0;
                    cm_crc_done <= 1'b0;
                    tx_sel_cm   <= 1'b1;
                    tx_start    <= 1'b1;
                    tx_is_pri   <= 1'b1;
                    tx_speed    <= 2'd0; // S100 Cycle-Start per IEEE 1394
                    tx_len      <= 7'd20;
                    cm_tx_cnt   <= cm_tx_cnt + 16'd1;
                end else begin
                    cm_crc_lfsr <= {cm_crc_lfsr[30:0], 1'b0} ^ (cm_lfsr_fb ? 32'h04C11DB7 : 32'h00000000);
                    cm_bit_sub  <= cm_bit_sub + 3'd1;
                    if (cm_bit_sub == 3'd7) begin
                        if (cm_byte_idx == 4'd15) begin
                            cm_crc_done <= 1'b1;
                        end else begin
                            cm_cur_byte <= cm_next_hdr_byte;
                            cm_byte_idx <= cm_byte_idx + 4'd1;
                        end
                    end else begin
                        cm_cur_byte <= {cm_cur_byte[6:0], 1'b0};
                    end
                end
            end else if (link_idle_q && !tx_start) begin
                if (cm_pend) begin
                    cm_pend     <= 1'b0;
                    cm_prep     <= 1'b1;
                    cm_byte_idx <= 4'd0;
                    cm_bit_sub  <= 3'd0;
                    cm_crc_done <= 1'b0;
                    cm_cur_byte <= 8'hFF; // byte 0 of 0xFFFF_008F
                    cm_crc_lfsr <= 32'hFFFF_FFFF;
                    cm_ct_lat   <= cycle_time;
                end else if (user_tx_pend && tx_wr_ptr != 7'd0) begin
                    user_tx_pend <= 1'b0;
                    tx_sel_cm    <= 1'b0;
                    tx_start     <= 1'b1;
                    tx_is_pri    <= 1'b0; // FairReq
                    tx_speed     <= user_tx_spd;
                    tx_len       <= tx_wr_ptr;
                end else if (user_tx_pend) begin
                    user_tx_pend <= 1'b0;
                end
            end

            // 3. Hardware wire-speed packet/byte/CRC counters
            rx_bv_q   <= rx_byte_valid;
            rx_eop_q  <= rx_eop;
            crc_ok_q  <= crc_ok_at_eop;
            clr_cnt_q <= (wr_cmd_vld && cmd_wait == 2'd0 && wr_is_3_grp && wr_cmd_dat[3:0] == 4'h0);

            bytes_cy <= 1'b0;
            pkts_cy  <= 1'b0;
            crc_cy   <= 1'b0;

            if (clr_cnt_q) begin
                hw_bytes_lo   <= 16'd0;
                hw_bytes_hi   <= 16'd0;
                hw_pkts_lo    <= 16'd0;
                hw_pkts_hi    <= 16'd0;
                hw_crc_lo     <= 16'd0;
                hw_crc_hi     <= 16'd0;
                pkt_had_bytes <= 1'b0;
            end else begin
                if (bytes_cy) hw_bytes_hi <= hw_bytes_hi + 16'd1;
                if (pkts_cy)  hw_pkts_hi  <= hw_pkts_hi  + 16'd1;
                if (crc_cy)   hw_crc_hi   <= hw_crc_hi   + 16'd1;

                if (rx_bv_q) begin
                    {bytes_cy, hw_bytes_lo} <= hw_bytes_lo + 16'd1;
                    pkt_had_bytes <= 1'b1;
                end
                if (rx_eop_q) begin
                    if (pkt_had_bytes) begin
                        {pkts_cy, hw_pkts_lo} <= hw_pkts_lo + 16'd1;
                        if (crc_ok_q)
                            {crc_cy, hw_crc_lo} <= hw_crc_lo + 16'd1;
                    end
                    pkt_had_bytes <= 1'b0;
                end
            end

            // 4. FSMC CSR & Command Writes (A16 == 0, pipelined 1 clk via wr_cmd_vld/wr_cmd_dat)
            if (wr_cmd_vld) begin
                case (cmd_wait)
                    2'd1: begin
                        // 17-bit LREQ WrReg: {1'b1, 3'b101, reg[3:0], data[7:0], 1'b0}
                        lreq_start <= 1'b1;
                        lreq_len   <= 5'd17;
                        lreq_frame <= {1'b1, 3'b101, pend_wr_reg, wr_cmd_dat, 1'b0, 7'd0};
                        cmd_wait   <= 2'd0;
                    end
                    2'd2: begin
                        local_node_id <= {10'h3FF, wr_cmd_dat[5:0]};
                        cmd_wait      <= 2'd0;
                    end
                    2'd3: begin
                        if (tx_wr_ptr < 7'd64)
                            tx_wr_ptr <= tx_wr_ptr + 7'd1;
                        cmd_wait <= 2'd0;
                    end
                    default: begin
                        case (wr_cmd_dat[7:4])
                            4'h1: begin
                                // 9-bit LREQ RdReg: {1'b1, 3'b100, reg[3:0], 1'b0}
                                phy_stat_fresh <= 1'b0;
                                lreq_start     <= 1'b1;
                                lreq_len       <= 5'd9;
                                lreq_frame     <= {1'b1, 3'b100, wr_cmd_dat[3:0], 1'b0, 15'd0};
                            end
                            4'h2: begin
                                pend_wr_reg <= wr_cmd_dat[3:0];
                                cmd_wait    <= 2'd1;
                            end
                            4'h3: begin
                                if (wr_cmd_dat[3:2] == 2'b00) begin
                                    if (wr_cmd_dat[1:0] == 2'd2)      auto_ack_en <= 1'b0; // 0x32
                                    else if (wr_cmd_dat[1:0] == 2'd3) auto_ack_en <= 1'b1; // 0x33
                                    else if (wr_cmd_dat[1:0] == 2'd1) csr_idx     <= wr_cmd_dat;
                                end else begin
                                    csr_idx <= wr_cmd_dat; // 0x34..0x3F CSR read indices
                                end
                            end
                            4'hE: begin
                                case (wr_cmd_dat[3:0])
                                    4'h0: cm_en           <= 1'b0;
                                    4'h1: cm_en           <= 1'b1;
                                    4'h2: begin hdv_filter_en <= 1'b0; fifo_clr <= 1'b1; end
                                    4'h3: begin hdv_filter_en <= 1'b1; fifo_clr <= 1'b1; end
                                    4'h4: async_rx_rdy    <= 1'b0;
                                    4'h5: bus_rst_latched <= 1'b0;
                                    4'h6: cmd_wait        <= 2'd2;
                                    4'h7: fifo_clr        <= 1'b1;
                                    4'h8: tx_wr_ptr       <= 7'd0;
                                    4'h9: cmd_wait        <= 2'd3;
                                    4'hA: begin user_tx_spd <= 2'd0; user_tx_pend <= 1'b1; end
                                    4'hB: begin user_tx_spd <= 2'd1; user_tx_pend <= 1'b1; end
                                    default: begin user_tx_spd <= 2'd2; user_tx_pend <= 1'b1; end
                                endcase
                            end
                            4'hF: port_io_mask <= wr_cmd_dat[1:0];
                            default: csr_idx <= wr_cmd_dat;
                        endcase
                    end
                endcase
            end

            // 5. Indexed CSR Read Mux (A16 == 0, split into parallel 16-way lo/hi stages for >54 MHz timing)
            status_csr_q   <= {bus_reset_seen, lreq_busy, ~rx_empty, lps, linkon, cna, rx_last_speed};
            ctrl_csr_q     <= {cm_en, hdv_filter_en, auto_ack_en, user_tx_busy_flag, async_rx_rdy, bus_rst_latched, 2'b00};
            csr_idx_mbox_q <= (csr_idx[7:6] == 2'b01);
            csr_idx_hi_q   <= csr_idx[5];
            case (csr_idx[3:0])
                4'h0: csr_lo_q <= 8'h42; // 'B' Magic
                4'h1: csr_lo_q <= status_csr_q;
                4'h2: csr_lo_q <= {phy_stat_fresh, 3'b000, last_phy_addr};
                4'h3: csr_lo_q <= last_phy_data;
                4'h4: csr_lo_q <= cycle_time[7:0];
                4'h5: csr_lo_q <= cycle_time[15:8];
                4'h6: csr_lo_q <= cycle_time[23:16];
                4'h7: csr_lo_q <= cycle_time[31:24];
                4'h8: csr_lo_q <= rx_count[7:0];
                4'h9: csr_lo_q <= rx_count[15:8];
                4'hA: csr_lo_q <= local_node_id[7:0];
                4'hB: csr_lo_q <= local_node_id[15:8];
                4'hC: csr_lo_q <= hw_bytes_lo[7:0];
                4'hD: csr_lo_q <= hw_bytes_lo[15:8];
                4'hE: csr_lo_q <= hw_bytes_hi[7:0];
                4'hF: csr_lo_q <= hw_bytes_hi[15:8];
            endcase
            case (csr_idx[3:0])
                4'h4: csr_hi_q <= hw_pkts_lo[7:0];
                4'h5: csr_hi_q <= hw_pkts_lo[15:8];
                4'h6: csr_hi_q <= hw_pkts_hi[7:0];
                4'h7: csr_hi_q <= hw_pkts_hi[15:8];
                4'h8: csr_hi_q <= hw_crc_lo[7:0];
                4'h9: csr_hi_q <= hw_crc_lo[15:8];
                4'hA: csr_hi_q <= hw_crc_hi[7:0];
                4'hB: csr_hi_q <= hw_crc_hi[15:8];
                4'hC: csr_hi_q <= ctrl_csr_q;
                4'hD: csr_hi_q <= async_rx_len;
                4'hE: csr_hi_q <= cm_tx_cnt[7:0];
                4'hF: csr_hi_q <= cm_tx_cnt[15:8];
                default: csr_hi_q <= 8'h00;
            endcase
            csr_rd_out <= csr_idx_mbox_q ? async_rx_rdata_q : (csr_idx_hi_q ? csr_hi_q : csr_lo_q);
        end
    end
endmodule
