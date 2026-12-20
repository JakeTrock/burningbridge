// IEEE 1394a Sub-Microsecond Hardware Auto-Ack & Async Packet Classifier
// 1. Issues ImmReq at byte 4 during reception of unicast Async packets addressed to local_node_id
// 2. Replies ack_complete (0x1E) for Async Responses, ack_pending (0x2D) for Async Requests,
//    ack_busy_X (0x4B) when Async RX Mailbox is occupied, or cancels Grant if header CRC failed.
`default_nettype none

module auto_ack_fsm (
    input  wire        sclk,
    input  wire        rst_n,

    input  wire        auto_ack_en,
    input  wire [15:0] local_node_id,   // e.g. 16'hFFC1
    input  wire        async_mbox_busy, // 1 when 64B Async RX Mailbox holds an unread packet

    input  wire        rx_active,
    input  wire        rx_byte_valid,
    input  wire [7:0]  rx_byte,
    input  wire        rx_eop,

    input  wire        crc_ok,          // Pipelined 0xC704DD7B residual match from crc32_ieee1394
    output reg         crc_reseed,      // Registered lookahead: high when byte 8 (tcode 0xA) or byte 20 (block) arrives
    output wire        pkt_crc_ok,      // Combined Header CRC + optional Data Block CRC validity at rx_eop

    output reg         ack_imm_req,     // Pulse during RX to trigger 8-bit LREQ ImmReq
    output reg         ack_tx_req,      // Pulse on rx_eop to transmit ack_tx_byte
    output reg         ack_cancel,      // Pulse on rx_eop if header CRC failed
    output reg  [7:0]  ack_tx_byte,
    output reg         pkt_accept,      // Valid packet seen
    output reg         async_pkt_accept // Valid unicast/broadcast Async packet for MCU mailbox
);
    localparam [3:0] ACK_COMPLETE   = 4'h1; // -> 0x1E
    localparam [3:0] ACK_PENDING    = 4'h2; // -> 0x2D
    localparam [3:0] ACK_BUSY_X     = 4'h4; // -> 0x4B
    localparam [3:0] ACK_DATA_ERROR = 4'hD; // -> 0xD2

    reg [4:0]  byte_cnt;
    reg        cnt_ge8;
    reg        cnt_ge16;
    reg [15:0] dst_id;
    reg        dst_is_bcast;
    reg        dst_is_us;
    reg [3:0]  tcode;
    reg        hdr_crc_ok;
    reg        has_data_blk;
    reg        imm_fired;

    wire is_broadcast_raw      = (dst_id[5:0] == 6'h3F);
    wire is_unicast_for_us_raw = !is_broadcast_raw &&
                                 (dst_id[5:0] == local_node_id[5:0]) &&
                                 (dst_id[15:6] == 10'h3FF || dst_id[15:6] == local_node_id[15:6]);
    wire is_isoch              = (tcode == 4'hA);
    wire is_cycle_start        = (tcode == 4'h8);
    wire is_resp_tcode         = (tcode == 4'h2 || tcode == 4'h6 || tcode == 4'h7 || tcode == 4'hB);
    wire is_data_blk_tcode     = (tcode == 4'h1 || tcode == 4'h7 || tcode == 4'h9 || tcode == 4'hB);

    assign pkt_crc_ok = has_data_blk ? (hdr_crc_ok && crc_ok) : crc_ok;

    always @(posedge sclk or negedge rst_n) begin
        if (!rst_n) begin
            byte_cnt         <= 5'd0;
            cnt_ge8          <= 1'b0;
            cnt_ge16         <= 1'b0;
            dst_id           <= 16'd0;
            dst_is_bcast     <= 1'b0;
            dst_is_us        <= 1'b0;
            tcode            <= 4'd0;
            crc_reseed       <= 1'b0;
            hdr_crc_ok       <= 1'b0;
            has_data_blk     <= 1'b0;
            imm_fired        <= 1'b0;
            ack_imm_req      <= 1'b0;
            ack_tx_req       <= 1'b0;
            ack_cancel       <= 1'b0;
            ack_tx_byte      <= 8'h00;
            pkt_accept       <= 1'b0;
            async_pkt_accept <= 1'b0;
        end else begin
            ack_imm_req      <= 1'b0;
            ack_tx_req       <= 1'b0;
            ack_cancel       <= 1'b0;
            pkt_accept       <= 1'b0;
            async_pkt_accept <= 1'b0;

            if (!rx_active && !rx_eop) begin
                byte_cnt     <= 5'd0;
                cnt_ge8      <= 1'b0;
                cnt_ge16     <= 1'b0;
                dst_is_bcast <= 1'b0;
                dst_is_us    <= 1'b0;
                crc_reseed   <= 1'b0;
                hdr_crc_ok   <= 1'b0;
                has_data_blk <= 1'b0;
                imm_fired    <= 1'b0;
            end else if (rx_byte_valid) begin
                case (byte_cnt)
                    5'd0: dst_id[15:8] <= rx_byte;
                    5'd1: dst_id[7:0]  <= rx_byte;
                    5'd2: begin
                        dst_is_bcast <= is_broadcast_raw;
                        dst_is_us    <= is_unicast_for_us_raw;
                    end
                    5'd3: begin
                        tcode <= rx_byte[7:4];
                        // Fire ImmReq as soon as unicast destination & non-isoch/non-cycle-start tcode are known!
                        if (auto_ack_en && dst_is_us &&
                            rx_byte[7:4] != 4'hA && rx_byte[7:4] != 4'h8) begin
                            ack_imm_req <= 1'b1;
                            imm_fired   <= 1'b1;
                        end
                    end
                    5'd7:  cnt_ge8  <= 1'b1;
                    5'd15: cnt_ge16 <= 1'b1;
                    default: ;
                endcase

                // Pre-compute crc_reseed 1 byte early so u_crc32 gets a direct flip-flop output (>55 MHz Fmax)
                crc_reseed <= (is_isoch && byte_cnt == 5'd7) ||
                              (is_data_blk_tcode && byte_cnt == 5'd19);

                // Latch Header CRC result right as the first Data Block byte re-seeds u_crc32
                if (crc_reseed) begin
                    hdr_crc_ok   <= crc_ok;
                    has_data_blk <= 1'b1;
                end
                if (byte_cnt != 5'd24)
                    byte_cnt <= byte_cnt + 5'd1;
            end

            if (rx_eop && cnt_ge8) begin
                if (is_isoch || is_cycle_start) begin
                    pkt_accept <= pkt_crc_ok;
                end else if (dst_is_bcast) begin
                    if (pkt_crc_ok) begin
                        pkt_accept       <= 1'b1;
                        async_pkt_accept <= !async_mbox_busy;
                    end
                end else if (dst_is_us && cnt_ge16) begin
                    if (!auto_ack_en) begin
                        if (pkt_crc_ok) begin
                            pkt_accept       <= 1'b1;
                            async_pkt_accept <= !async_mbox_busy;
                        end
                    end else if ((has_data_blk && !hdr_crc_ok) || (!has_data_blk && !crc_ok)) begin
                        // Bad header CRC: cancel ImmReq grant without sending Ack (SLLS424G)
                        if (imm_fired)
                            ack_cancel <= 1'b1;
                    end else if (!pkt_crc_ok) begin
                        // Valid header CRC, bad data payload CRC -> ack_data_error (0xD2)
                        ack_tx_req  <= 1'b1;
                        ack_tx_byte <= {ACK_DATA_ERROR, ~ACK_DATA_ERROR};
                    end else if (async_mbox_busy) begin
                        // Mailbox busy -> ack_busy_X (0x4B) so peer retries cleanly
                        ack_tx_req  <= 1'b1;
                        ack_tx_byte <= {ACK_BUSY_X, ~ACK_BUSY_X};
                    end else begin
                        ack_tx_req       <= 1'b1;
                        ack_tx_byte      <= is_resp_tcode ? {ACK_COMPLETE, ~ACK_COMPLETE}
                                                          : {ACK_PENDING,  ~ACK_PENDING};
                        pkt_accept       <= 1'b1;
                        async_pkt_accept <= 1'b1;
                    end
                end
            end
        end
    end
endmodule
