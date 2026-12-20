// IEEE 1394-1995 / 1394a 8-bit per cycle parallel CRC-32 (polynomial 0x04C11DB7, MSB-first)
`default_nettype none

module crc32_ieee1394 (
    input  wire        clk,
    input  wire        init,     // Synchronous reset to 0xFFFF_FFFF
    input  wire        reseed,   // Re-seed from 0xFFFF_FFFF on this byte (start of 1394 Data Block after Header CRC)
    input  wire        en,       // Feed 1 byte (MSB first)
    input  wire [7:0]  data_in,
    output reg  [31:0] crc_reg,
    output wire [31:0] crc_inv,  // ~crc_reg (wire format transmitted on 1394 bus)
    output wire        crc_ok    // 1-LUT pipelined match for residual 0xC704DD7B
);
    assign crc_inv = ~crc_reg;

    reg [3:0] crc_part_ok;
    assign crc_ok = &crc_part_ok;

    integer i;
    reg [31:0] next_crc;
    reg        fb;

    always @(*) begin
        next_crc = reseed ? 32'hFFFF_FFFF : crc_reg;
        for (i = 7; i >= 0; i = i - 1) begin
            fb = next_crc[31] ^ data_in[i];
            next_crc = {next_crc[30:0], 1'b0} ^ (fb ? 32'h04C11DB7 : 32'h00000000);
        end
    end

    always @(posedge clk) begin
        if (init) begin
            crc_reg     <= 32'hFFFF_FFFF;
            crc_part_ok <= 4'b0000;
        end else if (en) begin
            crc_reg     <= next_crc;
            crc_part_ok <= {
                (next_crc[31:24] == 8'hC7),
                (next_crc[23:16] == 8'h04),
                (next_crc[15:8]  == 8'hDD),
                (next_crc[7:0]   == 8'h7B)
            };
        end
    end
endmodule
