// Behavioral TSB41AB2 PHY + CH32V307 FSMC Testbench for top_burningbridge
`timescale 1ns/1ps
`default_nettype none

module tb_burningbridge;
    reg  pmod_sclk = 1'b0;
    always #10.172 pmod_sclk = ~pmod_sclk; // 49.152 MHz (20.345 ns period)

    reg  [1:0] tb_ctl_drv = 2'b00;
    reg        tb_ctl_en  = 1'b1;
    reg  [7:0] tb_d_drv   = 8'h00;
    reg        tb_d_en    = 1'b1;

    wire pmod_ctl0 = tb_ctl_en ? tb_ctl_drv[1] : 1'bz;
    wire pmod_ctl1 = tb_ctl_en ? tb_ctl_drv[0] : 1'bz;
    wire [7:0] pmod_d_bus = tb_d_en ? tb_d_drv : 8'hzz;

    wire lreq;
    reg  lps    = 1'b1;
    reg  linkon = 1'b1;
    reg  cna    = 1'b0;
    wire phy_reset_n;

    reg  [7:0] tb_fsmc_drv = 8'h00;
    reg        tb_fsmc_en  = 1'b0;
    wire [7:0] fsmc_d_bus  = tb_fsmc_en ? tb_fsmc_drv : 8'hzz;
    reg  fsmc_noe = 1'b1;
    reg  fsmc_nwe = 1'b1;
    reg  fsmc_ne1 = 1'b1;
    reg  fsmc_a16 = 1'b0;

    wire fpga_irq;
    wire fpga_act;

    top_burningbridge dut (
        .pmod_sclk   (pmod_sclk),
        .pmod_ctl0   (pmod_ctl0),
        .pmod_ctl1   (pmod_ctl1),
        .pmod_d0     (pmod_d_bus[0]),
        .pmod_d1     (pmod_d_bus[1]),
        .pmod_d2     (pmod_d_bus[2]),
        .pmod_d3     (pmod_d_bus[3]),
        .pmod_d4     (pmod_d_bus[4]),
        .pmod_d5     (pmod_d_bus[5]),
        .pmod_d6     (pmod_d_bus[6]),
        .pmod_d7     (pmod_d_bus[7]),
        .lreq        (lreq),
        .lps         (lps),
        .linkon      (linkon),
        .cna         (cna),
        .phy_reset_n (phy_reset_n),
        .fsmc_d0     (fsmc_d_bus[0]),
        .fsmc_d1     (fsmc_d_bus[1]),
        .fsmc_d2     (fsmc_d_bus[2]),
        .fsmc_d3     (fsmc_d_bus[3]),
        .fsmc_d4     (fsmc_d_bus[4]),
        .fsmc_d5     (fsmc_d_bus[5]),
        .fsmc_d6     (fsmc_d_bus[6]),
        .fsmc_d7     (fsmc_d_bus[7]),
        .fsmc_noe    (fsmc_noe),
        .fsmc_nwe    (fsmc_nwe),
        .fsmc_ne1    (fsmc_ne1),
        .fsmc_a16    (fsmc_a16),
        .fpga_irq    (fpga_irq),
        .fpga_act    (fpga_act)
    );

    integer i;
    reg [7:0] pkt [0:15];

    initial begin
        // 1394a Async Read Quadlet Request to Node 0xFFC0 (tcode = 0x4) + valid IEEE 1394 CRC-32
        pkt[0]  = 8'hFF; pkt[1]  = 8'hC0; pkt[2]  = 8'h00; pkt[3]  = 8'h40;
        pkt[4]  = 8'hFF; pkt[5]  = 8'hC1; pkt[6]  = 8'hFF; pkt[7]  = 8'hFF;
        pkt[8]  = 8'hF0; pkt[9]  = 8'h00; pkt[10] = 8'h04; pkt[11] = 8'h00;
        pkt[12] = 8'h0D; pkt[13] = 8'hEA; pkt[14] = 8'h54; pkt[15] = 8'h61;

        repeat (24) @(posedge pmod_sclk);

        // Stream 16-byte packet over CTL=2'b10 (RECEIVE)
        for (i = 0; i < 16; i = i + 1) begin
            @(posedge pmod_sclk);
            tb_ctl_drv <= 2'b10;
            tb_d_drv   <= pkt[i];
        end

        // End of packet -> return to IDLE and release bus for Link Auto-Ack
        @(posedge pmod_sclk);
        tb_ctl_drv <= 2'b00;
        tb_d_drv   <= 8'h00;
        @(posedge pmod_sclk);
        tb_ctl_en  <= 1'b0;
        tb_d_en    <= 1'b0;

        repeat (6) @(posedge pmod_sclk);
        $display("Simulation complete: fpga_irq=%b", fpga_irq);
        $finish;
    end
endmodule
