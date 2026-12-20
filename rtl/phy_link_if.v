// TI TSB41AB2 49.152 MHz PHY-Link Interface (CTL[0:1], D[0:7], LREQ)
// Full RX (S100/S200/S400) + IEEE 1394a ImmReq Auto-Ack TX + General Packet TX (PriReq / FairReq).
// Note: d_in[7:0] / d_out[7:0] are mapped in TI big-endian order {D0, D1, D2, D3, D4, D5, D6, D7}
// so D0 = bit [7] (MSB) and D7 = bit [0] (LSB), matching TSB41AB2 SLLS424G Tables 12-20.
`default_nettype none

module phy_link_if (
    input  wire        sclk,         // 49.152 MHz from TSB41AB2 SYSCLK
    input  wire        rst_n,

    // PHY-Link bidirectional bus ({CTL0, CTL1} and {D0..D7})
    input  wire [1:0]  ctl_in,
    output reg  [1:0]  ctl_out,
    output reg         ctl_oe,
    input  wire [7:0]  d_in,
    output reg  [7:0]  d_out,
    output reg         d_oe,
    output reg         lreq,

    // Register R/W LREQ command interface (9 bits RdReg, 17 bits WrReg)
    input  wire        lreq_start,
    input  wire [4:0]  lreq_len,
    input  wire [23:0] lreq_frame,   // MSB-aligned LREQ bit sequence
    output wire        lreq_busy,

    // PHY Status register capture (CTL == 2'b01)
    output reg         phy_stat_valid,
    output reg  [3:0]  phy_reg_addr,
    output reg  [7:0]  phy_reg_data,
    output reg         bus_reset_seen,

    // Packet RX stream (supports S100 2-bit, S200 4-bit, and S400 8-bit)
    output reg         rx_active,
    output reg         rx_byte_valid,
    output reg  [7:0]  rx_byte,
    output reg         rx_eop,
    output reg  [1:0]  rx_last_speed, // 0=S100, 1=S200, 2=S400

    // Immediate Auto-Ack TX hook (SLLS424G: ImmReq issued during RX, transmitted upon Grant)
    input  wire        ack_imm_req,   // Pulse during RX once unicast dest_id matches
    input  wire        ack_tx_req,    // Pulse on rx_eop with valid ack_tx_byte
    input  wire        ack_cancel,    // Pulse on rx_eop if header CRC failed after ImmReq
    input  wire [7:0]  ack_tx_byte,
    output reg         ack_tx_done,

    // General Packet TX interface (8 kHz Cycle-Start PriReq & Async FairReq)
    input  wire        tx_start,
    input  wire        tx_is_pri,     // 1 = PriReq (3'b010), 0 = FairReq (3'b011)
    input  wire [1:0]  tx_speed,      // 0 = S100, 1 = S200, 2 = S400
    input  wire [6:0]  tx_len,        // Bytes to transmit (1..64)
    output wire [5:0]  tx_rd_idx,     // Current byte index into TX buffer (0..63)
    input  wire [7:0]  tx_rd_byte,    // Byte data at tx_rd_idx
    output reg         tx_busy,
    output reg         tx_done
);
    localparam CTL_IDLE    = 2'b00;
    localparam CTL_STATUS  = 2'b01;
    localparam CTL_RECEIVE = 2'b10;
    localparam CTL_GRANT   = 2'b11;

    localparam LCTL_IDLE   = 2'b00;
    localparam LCTL_HOLD   = 2'b01;
    localparam LCTL_TX     = 2'b10;

    // TSB41AB2 SLLS424G Table 15 3-bit LREQ speed encoding: 000=S100, 010=S200, 100=S400
    function [2:0] lreq_spd3(input [1:0] spd);
        case (spd)
            2'd0:    lreq_spd3 = 3'b000;
            2'd1:    lreq_spd3 = 3'b010;
            default: lreq_spd3 = 3'b100;
        endcase
    endfunction

    // Format current TX byte slice onto D[0:7] ({D0..D7} = [7:0]) for S100/S200/S400
    function [7:0] tx_symbol(input [7:0] b, input [1:0] spd, input [1:0] sub);
        case (spd)
            2'd0: begin // S100: 2 bits/clk on D0(7), D1(6)
                case (sub)
                    2'd0: tx_symbol = {b[7:6], 6'd0};
                    2'd1: tx_symbol = {b[5:4], 6'd0};
                    2'd2: tx_symbol = {b[3:2], 6'd0};
                    2'd3: tx_symbol = {b[1:0], 6'd0};
                endcase
            end
            2'd1: begin // S200: 4 bits/clk on D0..D3 (7:4)
                tx_symbol = sub[0] ? {b[3:0], 4'd0} : {b[7:4], 4'd0};
            end
            default: begin // S400: 8 bits/clk on D0..D7
                tx_symbol = b;
            end
        endcase
    endfunction

    function [1:0] max_sub_for_spd(input [1:0] spd);
        case (spd)
            2'd0:    max_sub_for_spd = 2'd3;
            2'd1:    max_sub_for_spd = 2'd1;
            default: max_sub_for_spd = 2'd0;
        endcase
    endfunction

    // FSM States
    localparam ST_IDLE      = 4'd0;
    localparam ST_RX_SKIP   = 4'd1;
    localparam ST_RX_DATA   = 4'd2;
    localparam ST_ACK_DEC   = 4'd3;
    localparam ST_ACK_WAIT  = 4'd4;
    localparam ST_ACK_TURN  = 4'd5;
    localparam ST_ACK_SEND  = 4'd6;
    localparam ST_TX_TURN   = 4'd7;
    localparam ST_TX_SEND   = 4'd8;
    localparam ST_BUS_IDLE1 = 4'd9;
    localparam ST_BUS_IDLE2 = 4'd10;

    (* fsm_encoding = "none" *) reg [3:0] state;

    // LREQ Serial Shifter (shared by ImmReq, Reg R/W, and Packet TX BusReq)
    reg [4:0]  lreq_cnt;
    reg [23:0] lreq_shift;
    assign lreq_busy = (lreq_cnt != 5'd0);

    // PHY Status Deserializer
    reg [3:0]  stat_nib_cnt;
    reg [15:0] stat_shift;

    // RX / Ack state
    reg [1:0]  cur_speed;
    reg [1:0]  sub_cnt;
    reg [5:0]  sub_shift;
    reg        imm_req_sent;
    reg        pending_ack_valid;
    reg [7:0]  pending_ack;
    reg [4:0]  ack_wait_tmr;

    // General TX state (supports PHY receive preemption per SLLS424G)
    reg        tx_need_lreq;
    reg        tx_wait_grant;
    reg        tx_pri_lat;
    reg [1:0]  tx_spd_lat;
    reg [6:0]  tx_len_lat;
    reg [6:0]  tx_idx;
    reg [6:0]  tx_rem;
    reg [1:0]  tx_preload;
    reg [7:0]  cur_tx_byte;
    reg [7:0]  nxt_tx_byte;
    reg [1:0]  tx_sub;
    reg [13:0] tx_grant_tmr;

    assign tx_rd_idx = tx_idx[5:0];

    always @(posedge sclk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= ST_IDLE;
            ctl_out           <= LCTL_IDLE;
            ctl_oe            <= 1'b0;
            d_out             <= 8'h00;
            d_oe              <= 1'b0;
            lreq              <= 1'b0;
            lreq_cnt          <= 5'd0;
            lreq_shift        <= 24'd0;
            rx_active         <= 1'b0;
            rx_byte_valid     <= 1'b0;
            rx_byte           <= 8'h00;
            rx_eop            <= 1'b0;
            rx_last_speed     <= 2'd0;
            ack_tx_done       <= 1'b0;
            imm_req_sent      <= 1'b0;
            pending_ack_valid <= 1'b0;
            pending_ack       <= 8'h00;
            ack_wait_tmr      <= 5'd0;
            cur_speed         <= 2'd0;
            sub_cnt           <= 2'd0;
            sub_shift         <= 6'd0;
            stat_nib_cnt      <= 4'd0;
            stat_shift        <= 16'd0;
            phy_stat_valid    <= 1'b0;
            phy_reg_addr      <= 4'd0;
            phy_reg_data      <= 8'd0;
            bus_reset_seen    <= 1'b0;
            tx_busy           <= 1'b0;
            tx_done           <= 1'b0;
            tx_need_lreq      <= 1'b0;
            tx_wait_grant     <= 1'b0;
            tx_pri_lat        <= 1'b0;
            tx_spd_lat        <= 2'd0;
            tx_len_lat        <= 7'd0;
            tx_idx            <= 7'd0;
            tx_rem            <= 7'd0;
            tx_preload        <= 2'd0;
            cur_tx_byte       <= 8'h00;
            nxt_tx_byte       <= 8'h00;
            tx_sub            <= 2'd0;
            tx_grant_tmr      <= 14'd0;
        end else begin
            rx_byte_valid  <= 1'b0;
            rx_eop         <= 1'b0;
            ack_tx_done    <= 1'b0;
            tx_done        <= 1'b0;
            phy_stat_valid <= 1'b0;

            // Pre-fetch byte 0 -> cur_tx_byte and byte 1 -> nxt_tx_byte from synchronous EBR during 8-clk LREQ
            if (tx_start && !tx_busy) begin
                tx_busy       <= 1'b1;
                tx_need_lreq  <= 1'b1;
                tx_wait_grant <= 1'b0;
                tx_pri_lat    <= tx_is_pri;
                tx_spd_lat    <= tx_speed;
                tx_len_lat    <= tx_len;
                tx_idx        <= 7'd0;
                tx_preload    <= 2'd1;
            end else if (tx_preload == 2'd1) begin
                tx_idx        <= 7'd1;
                tx_preload    <= 2'd2;
            end else if (tx_preload == 2'd2) begin
                cur_tx_byte   <= tx_rd_byte; // byte[0]
                tx_idx        <= 7'd2;
                tx_preload    <= 2'd3;
            end else if (tx_preload == 2'd3) begin
                nxt_tx_byte   <= tx_rd_byte; // byte[1], while EBR now outputs byte[2]!
                tx_preload    <= 2'd0;
            end

            // LREQ Serial Shifter (Priority: 1. ImmReq during RX, 2. External Reg R/W, 3. Pending TX BusReq in IDLE)
            if (lreq_busy) begin
                lreq_cnt   <= lreq_cnt - 5'd1;
                lreq       <= (lreq_cnt > 5'd1) ? lreq_shift[23] : 1'b0;
                lreq_shift <= lreq_shift << 1;
            end else if (ack_imm_req && rx_active && !imm_req_sent) begin
                // 8-bit ImmReq: {1'b1, 3'b000, spd3, 1'b0}
                imm_req_sent <= 1'b1;
                lreq_cnt     <= 5'd8;
                lreq         <= 1'b1;
                lreq_shift   <= {3'b000, lreq_spd3(cur_speed), 1'b0, 17'd0};
            end else if (lreq_start) begin
                lreq_cnt   <= lreq_len;
                lreq       <= lreq_frame[23];
                lreq_shift <= lreq_frame << 1;
            end else if (tx_need_lreq && state == ST_IDLE && ctl_in == CTL_IDLE) begin
                // 8-bit PriReq (010) or FairReq (011): {1'b1, type3, spd3, 1'b0}
                tx_need_lreq  <= 1'b0;
                tx_wait_grant <= 1'b1;
                tx_grant_tmr  <= 14'd0;
                lreq_cnt      <= 5'd8;
                lreq          <= 1'b1;
                lreq_shift    <= {(tx_pri_lat ? 3'b010 : 3'b011), lreq_spd3(tx_spd_lat), 1'b0, 17'd0};
            end else begin
                lreq <= 1'b0;
            end

            // Status frame deserialization (8 clocks of 2 bits on D0=d_in[7], D1=d_in[6])
            if (!ctl_oe && ctl_in == CTL_STATUS) begin
                stat_shift   <= {stat_shift[13:0], d_in[7], d_in[6]};
                stat_nib_cnt <= stat_nib_cnt + 4'd1;
                if (stat_nib_cnt == 4'd7) begin
                    phy_stat_valid <= 1'b1;
                    phy_reg_addr   <= stat_shift[9:6];
                    phy_reg_data   <= {stat_shift[5:0], d_in[7], d_in[6]};
                    if (stat_shift[11])
                        bus_reset_seen <= 1'b1;
                    stat_nib_cnt <= 4'd0;
                end
            end else begin
                stat_nib_cnt <= 4'd0;
            end

            case (state)
                ST_IDLE: begin
                    ctl_oe       <= 1'b0;
                    d_oe         <= 1'b0;
                    rx_active    <= 1'b0;
                    imm_req_sent <= 1'b0;
                    sub_cnt      <= 2'd0;

                    if (ctl_in == CTL_RECEIVE) begin
                        // Per SLLS424G: incoming RX cancels any pending non-ImmReq bus request in PHY
                        if (tx_wait_grant) begin
                            tx_wait_grant <= 1'b0;
                            tx_need_lreq  <= 1'b1;
                        end
                        if (d_in[7] == 1'b1) begin
                            state <= ST_RX_SKIP;
                        end else begin
                            rx_active <= 1'b1;
                            if (d_in[7:6] == 2'b00)      cur_speed <= 2'd0;
                            else if (d_in[7:4] == 4'h4)  cur_speed <= 2'd1;
                            else                         cur_speed <= 2'd2;
                            rx_last_speed <= (d_in[7:6] == 2'b00) ? 2'd0 : ((d_in[7:4] == 4'h4) ? 2'd1 : 2'd2);
                            state <= ST_RX_DATA;
                        end
                    end else if (ctl_in == CTL_GRANT && tx_wait_grant) begin
                        // Won bus arbitration! Next clock PHY drives Idle (00b), then releases to High-Z
                        tx_wait_grant <= 1'b0;
                        tx_rem        <= (tx_len_lat != 7'd0) ? (tx_len_lat - 7'd1) : 7'd0;
                        tx_sub        <= 2'd0;
                        if (max_sub_for_spd(tx_spd_lat) == 2'd0)
                            tx_idx <= 7'd3; // S400 1-byte/clk: advance synchronous EBR pipe 1 clk ahead
                        state         <= ST_TX_TURN;
                    end else if (tx_wait_grant) begin
                        tx_grant_tmr <= tx_grant_tmr + 14'd1;
                        if (tx_grant_tmr == 14'h3FFF) begin
                            // Safety abort on bus reset / lost grant
                            tx_wait_grant <= 1'b0;
                            tx_busy       <= 1'b0;
                        end
                    end
                end

                ST_RX_SKIP: begin
                    if (ctl_in != CTL_RECEIVE) begin
                        state <= ST_IDLE;
                    end else if (d_in[7] == 1'b0) begin
                        rx_active <= 1'b1;
                        sub_cnt   <= 2'd0;
                        if (d_in[7:6] == 2'b00)      cur_speed <= 2'd0;
                        else if (d_in[7:4] == 4'h4)  cur_speed <= 2'd1;
                        else                         cur_speed <= 2'd2;
                        rx_last_speed <= (d_in[7:6] == 2'b00) ? 2'd0 : ((d_in[7:4] == 4'h4) ? 2'd1 : 2'd2);
                        state <= ST_RX_DATA;
                    end
                end

                ST_RX_DATA: begin
                    if (ctl_in == CTL_RECEIVE) begin
                        case (cur_speed)
                            2'd0: begin
                                if (sub_cnt == 2'd3) begin
                                    rx_byte_valid <= 1'b1;
                                    rx_byte       <= {sub_shift[5:0], d_in[7:6]};
                                    sub_cnt       <= 2'd0;
                                end else begin
                                    sub_shift <= {sub_shift[3:0], d_in[7:6]};
                                    sub_cnt   <= sub_cnt + 2'd1;
                                end
                            end
                            2'd1: begin
                                if (sub_cnt[0] == 1'b1) begin
                                    rx_byte_valid <= 1'b1;
                                    rx_byte       <= {sub_shift[3:0], d_in[7:4]};
                                    sub_cnt       <= 2'd0;
                                end else begin
                                    sub_shift[3:0] <= d_in[7:4];
                                    sub_cnt        <= 2'd1;
                                end
                            end
                            default: begin
                                rx_byte_valid <= 1'b1;
                                rx_byte       <= d_in;
                            end
                        endcase
                    end else begin
                        rx_active <= 1'b0;
                        rx_eop    <= 1'b1;
                        // Wait 1 clock for auto_ack_fsm decision on rx_eop; note CTL_GRANT may already be on ctl_in!
                        if (imm_req_sent) begin
                            ack_wait_tmr <= 5'd0;
                            state        <= (ctl_in == CTL_GRANT) ? ST_ACK_TURN : ST_ACK_DEC;
                        end else begin
                            state <= ST_IDLE;
                        end
                    end
                end

                ST_ACK_DEC: begin
                    if (ack_tx_req) begin
                        pending_ack_valid <= 1'b1;
                        pending_ack       <= ack_tx_byte;
                    end else if (ack_cancel) begin
                        pending_ack_valid <= 1'b0;
                    end
                    if (ctl_in == CTL_GRANT) begin
                        state <= ST_ACK_TURN;
                    end else begin
                        state <= ST_ACK_WAIT;
                    end
                end

                ST_ACK_WAIT: begin
                    if (ctl_in == CTL_GRANT) begin
                        state <= ST_ACK_TURN;
                    end else if (ctl_in == CTL_RECEIVE || ack_wait_tmr == 5'd24) begin
                        pending_ack_valid <= 1'b0;
                        state             <= ST_IDLE;
                    end else begin
                        ack_wait_tmr <= ack_wait_tmr + 5'd1;
                    end
                end

                ST_ACK_TURN: begin
                    // PHY drives Idle (00b) on this cycle, then goes High-Z. Capture ack_tx_req if rx_eop went straight here.
                    if (ack_tx_req) begin
                        pending_ack_valid <= 1'b1;
                        pending_ack       <= ack_tx_byte;
                    end else if (ack_cancel) begin
                        pending_ack_valid <= 1'b0;
                    end

                    // On the NEXT clock (when PHY is High-Z), drive either LCTL_TX (ack) or LCTL_IDLE (cancel)
                    ctl_oe <= 1'b1;
                    d_oe   <= 1'b1;
                    if (ack_tx_req || (pending_ack_valid && !ack_cancel)) begin
                        ctl_out <= LCTL_TX;
                        d_out   <= tx_symbol(ack_tx_req ? ack_tx_byte : pending_ack, cur_speed, 2'd0);
                        tx_sub  <= 2'd0;
                        if (max_sub_for_spd(cur_speed) == 2'd0) begin
                            pending_ack_valid <= 1'b0;
                            ack_tx_done       <= 1'b1;
                            state             <= ST_BUS_IDLE1;
                        end else begin
                            tx_sub <= 2'd1;
                            state  <= ST_ACK_SEND;
                        end
                    end else begin
                        // Bad header CRC: release bus with 2 clocks of Idle (00b)
                        pending_ack_valid <= 1'b0;
                        ctl_out           <= LCTL_IDLE;
                        d_out             <= 8'h00;
                        state             <= ST_BUS_IDLE2;
                    end
                end

                ST_ACK_SEND: begin
                    ctl_out <= LCTL_TX;
                    d_out   <= tx_symbol(pending_ack, cur_speed, tx_sub);
                    if (tx_sub == max_sub_for_spd(cur_speed)) begin
                        pending_ack_valid <= 1'b0;
                        ack_tx_done       <= 1'b1;
                        state             <= ST_BUS_IDLE1;
                    end else begin
                        tx_sub <= tx_sub + 2'd1;
                    end
                end

                ST_TX_TURN: begin
                    // PHY is driving Idle (00b) during this cycle; take over bus on next clock edge!
                    ctl_oe  <= 1'b1;
                    d_oe    <= 1'b1;
                    ctl_out <= LCTL_TX;
                    d_out   <= tx_symbol(cur_tx_byte, tx_spd_lat, 2'd0);
                    if (max_sub_for_spd(tx_spd_lat) == 2'd0) begin
                        if (tx_rem == 7'd0) begin
                            tx_busy <= 1'b0;
                            tx_done <= 1'b1;
                            state   <= ST_BUS_IDLE1;
                        end else begin
                            cur_tx_byte <= nxt_tx_byte;
                            nxt_tx_byte <= tx_rd_byte;
                            tx_idx      <= 7'd4;
                            tx_rem      <= tx_rem - 7'd1;
                            tx_sub      <= 2'd0;
                            state       <= ST_TX_SEND;
                        end
                    end else begin
                        tx_sub <= 2'd1;
                        state  <= ST_TX_SEND;
                    end
                end

                ST_TX_SEND: begin
                    ctl_out <= LCTL_TX;
                    d_out   <= tx_symbol(cur_tx_byte, tx_spd_lat, tx_sub);
                    if (tx_sub == max_sub_for_spd(tx_spd_lat)) begin
                        tx_sub <= 2'd0;
                        if (tx_rem == 7'd0) begin
                            tx_busy <= 1'b0;
                            tx_done <= 1'b1;
                            state   <= ST_BUS_IDLE1;
                        end else begin
                            cur_tx_byte <= nxt_tx_byte;
                            nxt_tx_byte <= tx_rd_byte;
                            tx_idx      <= tx_idx + 7'd1;
                            tx_rem      <= tx_rem - 7'd1;
                        end
                    end else begin
                        tx_sub <= tx_sub + 2'd1;
                    end
                end

                ST_BUS_IDLE1: begin
                    // First of 2 mandatory LLC Idle (00b) cycles before High-Z (SLLS424G)
                    ctl_out <= LCTL_IDLE;
                    d_out   <= 8'h00;
                    state   <= ST_BUS_IDLE2;
                end

                ST_BUS_IDLE2: begin
                    // Second Idle (00b) cycle
                    ctl_out <= LCTL_IDLE;
                    d_out   <= 8'h00;
                    state   <= ST_IDLE;
                end

                default: state <= ST_IDLE;
            endcase
        end
    end
endmodule
