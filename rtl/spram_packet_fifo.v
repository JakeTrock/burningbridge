// 64 KiB Hardware-Framed Packet FIFO (2 x iCE40UP5K SB_SPRAM256KA) + 24.576 MHz IEEE 1394 CYCLE_TIME
// - Fully registered SPRAM address/data/wren inputs and outputs for >50 MHz timing closure on iCE40UP5K.
// - Packs incoming RX bytes 2-per-word (16-bit) so SPRAM writes consume <=50% of 49.152 MHz clocks
//   even at 400 Mbps (S400), leaving guaranteed interleaved read cycles for zero-stall FWFT FSMC reads.
// - Speculatively buffers incoming packet payload and commits [0xBB, 0x55, len_lo, len_hi, pkt_bytes...]
//   at rx_eop ONLY when packet passes filter (in hdv_filter_en=1: CRC-32 OK, tcode==0xA, iso_data_len > 8).
`default_nettype none

module spram_packet_fifo (
    input  wire        sclk,           // 49.152 MHz
    input  wire        rst_n,
    input  wire        fifo_clr,       // Synchronous pointer reset
    input  wire        hdv_filter_en,  // 1 = commit only non-empty CRC-valid Isoch (tcode 0xA, len > 8)

    // 24.576 MHz IEEE 1394 CYCLE_TIME & exact 8.000 kHz Cycle-Master tick
    output reg  [31:0] cycle_time,
    output reg         cycle_tick_8khz,

    // Packet RX Stream (from phy_link_if + crc32_ieee1394)
    input  wire        rx_active,
    input  wire        rx_byte_valid,
    input  wire [7:0]  rx_byte,
    input  wire        rx_eop,
    input  wire        crc_ok_at_eop,

    // FIFO Status & FWFT Byte Read Port (to fsmc_slave_if)
    output wire        rx_full,
    output reg         rx_empty,
    output reg  [15:0] rx_count,
    input  wire        rx_rd_en,       // Advances to next byte (pulsed at end of FSMC read strobe)
    output wire [7:0]  rx_rd_data
);
    // 1. 24.576 MHz IEEE 1394 CYCLE_TIME counter + 8.000 kHz (125.000 us) tick
    reg div2;
    always @(posedge sclk or negedge rst_n) begin
        if (!rst_n) begin
            div2            <= 1'b0;
            cycle_time      <= 32'd0;
            cycle_tick_8khz <= 1'b0;
        end else begin
            cycle_tick_8khz <= 1'b0;
            div2 <= ~div2;
            if (div2) begin
                if (cycle_time[11:0] == 12'd3071) begin
                    cycle_time[11:0] <= 12'd0;
                    cycle_tick_8khz  <= 1'b1;
                    if (cycle_time[24:12] == 13'd7999) begin
                        cycle_time[24:12] <= 13'd0;
                        cycle_time[31:25] <= cycle_time[31:25] + 7'd1;
                    end else begin
                        cycle_time[24:12] <= cycle_time[24:12] + 13'd1;
                    end
                end else begin
                    cycle_time[11:0] <= cycle_time[11:0] + 12'd1;
                end
            end
        end
    end

    // 2. 64 KiB Ring Buffer (32,768 x 16-bit words across 2 x SB_SPRAM256KA)
    reg [14:0] wr_wptr;
    reg [14:0] wr_wptr_p1;
    reg [14:0] wr_wptr_p2;
    reg [14:0] spec_wptr;
    reg [14:0] rd_wptr;
    reg [15:0] used_words;

    // FWFT 16-bit Read Prefetch Stage (2-word lookahead around registered SPRAM for zero-wait FSMC bursts)
    reg [15:0] rd_hold;
    reg        rd_hold_valid;
    reg        rd_byte_sel;
    reg [15:0] rd_next;
    reg        rd_next_valid;
    reg [16:0] readable_bytes;
    reg [1:0]  spram_rd_pipe;
    reg [1:0]  spram_rd_bank_pipe;

    assign rx_full    = used_words[15] || (used_words[14:10] == 5'b11111);
    assign rx_rd_data = rd_byte_sel ? rd_hold[15:8] : rd_hold[7:0];

    // Speculative Packet Capture & Commit FSM
    localparam CM_CAPTURE = 3'd0;
    localparam CM_DECIDE  = 3'd1;
    localparam CM_ODD     = 3'd2;
    localparam CM_HDR0    = 3'd3;
    localparam CM_HDR1    = 3'd4;

    reg [2:0]  cm_state;
    reg        crc_ok_lat;
    reg [15:0] pkt_bytes;
    reg [7:0]  even_byte;
    reg        iso_len_gt8;
    reg [7:0]  iso_len_hi;
    reg [3:0]  pkt_tcode;
    reg        pkt_ovf;
    reg        in_pkt;

    // Registered inputs directly driving SB_SPRAM256KA pins (eliminates cross-chip combinational delay)
    reg [13:0] spram_addr_r;
    reg [15:0] spram_wdata_r;
    reg        spram_we0_r;
    reg        spram_we1_r;

    wire [15:0] spram0_dout, spram1_dout;

    SB_SPRAM256KA u_spram0 (
        .ADDRESS    (spram_addr_r),
        .DATAIN     (spram_wdata_r),
        .MASKWREN   (4'b1111),
        .WREN       (spram_we0_r),
        .CHIPSELECT (1'b1),
        .CLOCK      (sclk),
        .STANDBY    (1'b0),
        .SLEEP      (1'b0),
        .POWEROFF   (1'b1),
        .DATAOUT    (spram0_dout)
    );

    SB_SPRAM256KA u_spram1 (
        .ADDRESS    (spram_addr_r),
        .DATAIN     (spram_wdata_r),
        .MASKWREN   (4'b1111),
        .WREN       (spram_we1_r),
        .CHIPSELECT (1'b1),
        .CLOCK      (sclk),
        .STANDBY    (1'b0),
        .SLEEP      (1'b0),
        .POWEROFF   (1'b1),
        .DATAOUT    (spram1_dout)
    );

    reg         wr_req;
    reg [14:0]  wr_req_addr;
    reg [15:0]  wr_req_data;

    always @(*) begin
        wr_req      = 1'b0;
        wr_req_addr = spec_wptr;
        wr_req_data = {rx_byte, even_byte};

        case (cm_state)
            CM_CAPTURE: begin
                if (rx_byte_valid && !pkt_ovf && pkt_bytes[0]) begin
                    wr_req      = 1'b1;
                    wr_req_addr = spec_wptr;
                    wr_req_data = {rx_byte, even_byte};
                end
            end
            CM_ODD: begin
                wr_req      = 1'b1;
                wr_req_addr = spec_wptr;
                wr_req_data = {8'h00, even_byte};
            end
            CM_HDR0: begin
                wr_req      = 1'b1;
                wr_req_addr = wr_wptr;
                wr_req_data = 16'h55BB;
            end
            CM_HDR1: begin
                wr_req      = 1'b1;
                wr_req_addr = wr_wptr_p1;
                wr_req_data = pkt_bytes;
            end
            default: ;
        endcase
    end

    reg used_nonzero;
    reg need_prefetch_r;
    wire spram_do_rd = need_prefetch_r && !wr_req;

    reg pkt_ge20, pkt_ge4;
    wire keep_pkt = !pkt_ovf && (
        hdv_filter_en
            ? (crc_ok_lat && (pkt_tcode == 4'hA) && iso_len_gt8 && pkt_ge20)
            : pkt_ge4
    );

    reg        commit_pend;
    reg        commit_delayed;
    reg [14:0] commit_words_lat;

    wire       push_word  = spram_rd_pipe[1];
    wire [15:0] push_data = spram_rd_bank_pipe[1] ? spram1_dout : spram0_dout;
    wire       pop_byte   = rx_rd_en && rd_hold_valid;
    wire       pop_word   = pop_byte && rd_byte_sel;
    wire       do_commit  = commit_delayed && !pop_byte;

    always @(posedge sclk or negedge rst_n) begin
        if (!rst_n) begin
            wr_wptr            <= 15'd0;
            wr_wptr_p1         <= 15'd1;
            wr_wptr_p2         <= 15'd2;
            spec_wptr          <= 15'd2;
            rd_wptr            <= 15'd0;
            used_words         <= 16'd0;
            used_nonzero       <= 1'b0;
            need_prefetch_r    <= 1'b0;
            rx_empty           <= 1'b1;
            rx_count           <= 16'd0;
            rd_hold            <= 16'h0000;
            rd_hold_valid      <= 1'b0;
            rd_byte_sel        <= 1'b0;
            rd_next            <= 16'h0000;
            rd_next_valid      <= 1'b0;
            readable_bytes     <= 17'd0;
            spram_rd_pipe      <= 2'b00;
            spram_rd_bank_pipe <= 2'b00;
            spram_addr_r       <= 14'd0;
            spram_wdata_r      <= 16'd0;
            spram_we0_r        <= 1'b0;
            spram_we1_r        <= 1'b0;
            cm_state           <= CM_CAPTURE;
            crc_ok_lat         <= 1'b0;
            pkt_bytes          <= 16'd0;
            pkt_ge20           <= 1'b0;
            pkt_ge4            <= 1'b0;
            even_byte          <= 8'h00;
            iso_len_gt8        <= 1'b0;
            iso_len_hi         <= 8'h00;
            pkt_tcode          <= 4'd0;
            pkt_ovf            <= 1'b0;
            in_pkt             <= 1'b0;
            commit_pend        <= 1'b0;
            commit_delayed     <= 1'b0;
            commit_words_lat   <= 15'd0;
        end else if (fifo_clr) begin
            wr_wptr            <= 15'd0;
            wr_wptr_p1         <= 15'd1;
            wr_wptr_p2         <= 15'd2;
            spec_wptr          <= 15'd2;
            rd_wptr            <= 15'd0;
            used_words         <= 16'd0;
            used_nonzero       <= 1'b0;
            need_prefetch_r    <= 1'b0;
            rx_empty           <= 1'b1;
            rx_count           <= 16'd0;
            rd_hold_valid      <= 1'b0;
            rd_byte_sel        <= 1'b0;
            rd_next_valid      <= 1'b0;
            readable_bytes     <= 17'd0;
            spram_rd_pipe      <= 2'b00;
            spram_we0_r        <= 1'b0;
            spram_we1_r        <= 1'b0;
            cm_state           <= CM_CAPTURE;
            crc_ok_lat         <= 1'b0;
            pkt_bytes          <= 16'd0;
            pkt_ge20           <= 1'b0;
            pkt_ge4            <= 1'b0;
            pkt_ovf            <= 1'b0;
            in_pkt             <= 1'b0;
            commit_pend        <= 1'b0;
            commit_delayed     <= 1'b0;
        end else begin
            // Drive registered SPRAM bus
            if (wr_req) begin
                spram_addr_r  <= wr_req_addr[13:0];
                spram_wdata_r <= wr_req_data;
                spram_we0_r   <= !wr_req_addr[14];
                spram_we1_r   <=  wr_req_addr[14];
            end else begin
                spram_addr_r  <= rd_wptr[13:0];
                spram_we0_r   <= 1'b0;
                spram_we1_r   <= 1'b0;
            end

            // Delay commit 1 clk so CM_HDR1 write lands in SPRAM before read can target it;
            // defer 1 extra clk if pop_byte pulses on the same cycle to keep single-adder carry chains.
            if (commit_pend) begin
                commit_pend    <= 1'b0;
                commit_delayed <= 1'b1;
            end else if (do_commit) begin
                commit_delayed <= 1'b0;
            end

            need_prefetch_r <= (!rd_hold_valid || !rd_next_valid) &&
                               (spram_rd_pipe == 2'b00) && !spram_do_rd &&
                               used_nonzero && !commit_pend && !commit_delayed;

            // 2-stage SPRAM Read Prefetch Pipeline + 2-word FWFT Buffer (rd_hold + rd_next)
            spram_rd_pipe      <= {spram_rd_pipe[0], spram_do_rd};
            spram_rd_bank_pipe <= {spram_rd_bank_pipe[0], rd_wptr[14]};
            if (spram_do_rd)
                rd_wptr <= rd_wptr + 15'd1;

            if (pop_word) begin
                rd_byte_sel <= 1'b0;
                if (rd_next_valid) begin
                    rd_hold       <= rd_next;
                    rd_hold_valid <= 1'b1;
                    rd_next       <= push_data;
                    rd_next_valid <= push_word;
                end else begin
                    rd_hold       <= push_data;
                    rd_hold_valid <= push_word;
                    rd_next_valid <= 1'b0;
                end
            end else begin
                if (pop_byte)
                    rd_byte_sel <= 1'b1;
                if (push_word) begin
                    if (!rd_hold_valid) begin
                        rd_hold       <= push_data;
                        rd_hold_valid <= 1'b1;
                        rd_byte_sel   <= 1'b0;
                    end else begin
                        rd_next       <= push_data;
                        rd_next_valid <= 1'b1;
                    end
                end
            end

            // Speculative Write & Header Commit FSM
            case (cm_state)
                CM_CAPTURE: begin
                    if (!rx_active && !rx_eop && !in_pkt) begin
                        spec_wptr <= wr_wptr_p2;
                        pkt_bytes <= 16'd0;
                        pkt_ge4   <= 1'b0;
                        pkt_ge20  <= 1'b0;
                        pkt_ovf   <= rx_full;
                    end

                    if (rx_active && !in_pkt) begin
                        in_pkt      <= 1'b1;
                        spec_wptr   <= wr_wptr_p2;
                        pkt_bytes   <= 16'd0;
                        pkt_ge4     <= 1'b0;
                        pkt_ge20    <= 1'b0;
                        iso_len_gt8 <= 1'b0;
                        pkt_ovf     <= rx_full;
                    end

                    if (rx_byte_valid) begin
                        case (pkt_bytes)
                            16'd0: iso_len_hi  <= rx_byte;
                            16'd1: iso_len_gt8 <= (iso_len_hi != 8'h00) || (rx_byte > 8'd8);
                            16'd3: begin
                                pkt_tcode <= rx_byte[7:4];
                                pkt_ge4   <= 1'b1;
                            end
                            16'd19: pkt_ge20 <= 1'b1;
                            default: ;
                        endcase

                        if (!pkt_ovf) begin
                            if (!pkt_bytes[0]) begin
                                even_byte <= rx_byte;
                            end else begin
                                spec_wptr <= spec_wptr + 15'd1;
                                if (pkt_bytes[11]) // >= 2048 B
                                    pkt_ovf <= 1'b1;
                            end
                        end
                        pkt_bytes <= pkt_bytes + 16'd1;
                    end

                    if (rx_eop) begin
                        in_pkt     <= 1'b0;
                        crc_ok_lat <= crc_ok_at_eop;
                        cm_state   <= CM_DECIDE;
                    end
                end

                CM_DECIDE: begin
                    if (keep_pkt) begin
                        cm_state <= pkt_bytes[0] ? CM_ODD : CM_HDR0;
                    end else begin
                        spec_wptr <= wr_wptr_p2;
                        pkt_bytes <= 16'd0;
                        cm_state  <= CM_CAPTURE;
                    end
                end

                CM_ODD: begin
                    spec_wptr <= spec_wptr + 15'd1;
                    cm_state  <= CM_HDR0;
                end

                CM_HDR0: begin
                    commit_words_lat <= spec_wptr - wr_wptr;
                    cm_state         <= CM_HDR1;
                end

                CM_HDR1: begin
                    wr_wptr     <= spec_wptr;
                    wr_wptr_p1  <= spec_wptr + 15'd1;
                    wr_wptr_p2  <= spec_wptr + 15'd2;
                    spec_wptr   <= spec_wptr + 15'd2;
                    commit_pend <= 1'b1;
                    pkt_bytes   <= 16'd0;
                    cm_state    <= CM_CAPTURE;
                end

                default: cm_state <= CM_CAPTURE;
            endcase

            // Exact byte count & registered empty flag for host status CSR
            rx_empty <= !rd_hold_valid && !rd_next_valid && !used_nonzero &&
                        (spram_rd_pipe == 2'b00) && !spram_do_rd;
            rx_count <= readable_bytes[16] ? 16'hFFFF : readable_bytes[15:0];

            // Single-carry-chain updates (do_commit is mutually exclusive with spram_do_rd and pop_byte)
            if (do_commit) begin
                used_words   <= used_words + {1'b0, commit_words_lat};
                used_nonzero <= 1'b1;
            end else if (spram_do_rd) begin
                used_words   <= used_words - 16'd1;
                used_nonzero <= (used_words != 16'd1);
            end

            if (do_commit) begin
                readable_bytes <= readable_bytes + {1'b0, commit_words_lat, 1'b0};
            end else if (pop_byte) begin
                readable_bytes <= readable_bytes - 17'd1;
            end
        end
    end
endmodule
