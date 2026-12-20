// CH32V307VCT6 8-Bit Asynchronous FSMC Driver for iCE40UP5K Link Layer
#include "board_pins.h"
#include <stddef.h>
#include <stdint.h>

// Minimal CH32V307 peripheral register pointers (RM0008 / CH32V30x Reference Manual)
#define RCC_AHBPCENR         (*(volatile uint32_t *)0x40021014UL)
#define RCC_APB2PCENR        (*(volatile uint32_t *)0x40021018UL)
#define AFIO_PCFR2           (*(volatile uint32_t *)0x4001001CUL)
#define FSMC_BCR1            (*(volatile uint32_t *)0xA0000000UL)
#define FSMC_BTR1            (*(volatile uint32_t *)0xA0000004UL)

void fsmc_fpga_init(void) {
    // 1. Enable AFIO + FSMC clocks
    RCC_APB2PCENR |= (1U << 0);  // AFIOEN
    RCC_AHBPCENR  |= (1U << 8);  // FSMCEN

    // 2. CRITICAL: Disable FSMC_NADV on PB7 (Pin 93) so USBHS_DP is untouched!
    AFIO_PCFR2 |= AFIO_PCFR2_FSMC_NADV_DIS;

    // 3. Configure FSMC Bank 1 Subbank 1 (NE1 = 0x6000_0000):
    //    8-bit data width (MWID=00), SRAM mode (MTYP=00), Write Enable (WREN=1),
    //     Non-multiplexed (MUXEN=0), Bank Enable (MBKEN=1).
    //    Safe high-speed timing @ 96 MHz HCLK (10.42 ns/clk) vs 49.152 MHz SCLK (20.35 ns/clk):
    //      ADDSET = 5 (52.1 ns -> 2.56 SCLK cycles NOE=1), DATAST = 6 (62.5 ns -> 3.07 SCLK cycles NOE=0)
    FSMC_BTR1 = (5U << 0) | (6U << 8);
    FSMC_BCR1 = (1U << 12) | (1U << 0);
}

uint8_t fpga_csr_read(uint8_t idx) {
    *FPGA_FSMC_CSR_ADDR = idx;
    for (volatile int i = 0; i < 12; ++i) {}
    return *FPGA_FSMC_CSR_ADDR;
}

uint16_t fpga_rx_fifo_count(void) {
    uint16_t lo = fpga_csr_read(BB_CSR_RX_COUNT_L);
    uint16_t hi = fpga_csr_read(BB_CSR_RX_COUNT_H);
    return (uint16_t)((hi << 8) | lo);
}

uint32_t fpga_read_cycle_time(void) {
    uint32_t b0 = fpga_csr_read(BB_CSR_CYCLE_TIME0 + 0);
    uint32_t b1 = fpga_csr_read(BB_CSR_CYCLE_TIME0 + 1);
    uint32_t b2 = fpga_csr_read(BB_CSR_CYCLE_TIME0 + 2);
    uint32_t b3 = fpga_csr_read(BB_CSR_CYCLE_TIME0 + 3);
    return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

int fpga_phy_reg_read(uint8_t reg_addr, uint8_t *val_out) {
    *FPGA_FSMC_CSR_ADDR = BB_CSR_CMD_PHY_RD(reg_addr);
    for (unsigned i = 0; i < 1000; ++i) {
        if ((fpga_csr_read(BB_CSR_STATUS) & 0x40U) == 0) { // !lreq_busy
            uint8_t a = fpga_csr_read(BB_CSR_PHY_ADDR);
            if (((a & 0x80U) != 0) && ((a & 0x0FU) == (reg_addr & 0x0FU))) {
                *val_out = fpga_csr_read(BB_CSR_PHY_DATA);
                return 0;
            }
        }
    }
    return -1;
}

void fpga_fifo_read_burst(uint8_t *dst, size_t len) {
    volatile uint8_t *fifo = FPGA_FSMC_FIFO_ADDR;
    size_t i = 0;
    for (; i + 16 <= len; i += 16) {
        dst[i +  0] = *fifo; dst[i +  1] = *fifo; dst[i +  2] = *fifo; dst[i +  3] = *fifo;
        dst[i +  4] = *fifo; dst[i +  5] = *fifo; dst[i +  6] = *fifo; dst[i +  7] = *fifo;
        dst[i +  8] = *fifo; dst[i +  9] = *fifo; dst[i + 10] = *fifo; dst[i + 11] = *fifo;
        dst[i + 12] = *fifo; dst[i + 13] = *fifo; dst[i + 14] = *fifo; dst[i + 15] = *fifo;
    }
    for (; i < len; ++i) {
        dst[i] = *fifo;
    }
}
