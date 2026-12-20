// BurningBridge CH32V307VCT6 Bring-Up Entry Point
// Boots iCE40UP5K over SPI2, verifies FSMC CSR magic ('B' = 0x42), reads TSB41AB2
// PHY Register 0 over LREQ, and drains RX FIFO packets to USB 2.0 HS Bulk IN.
#include "board_pins.h"
#include <stddef.h>
#include <stdint.h>

extern int      ice40_load_bitstream(const uint8_t *bitstream, size_t len);
extern void     fsmc_fpga_init(void);
extern uint8_t  fpga_csr_read(uint8_t idx);
extern uint16_t fpga_rx_fifo_count(void);
extern uint32_t fpga_read_cycle_time(void);
extern int      fpga_phy_reg_read(uint8_t reg_addr, uint8_t *val_out);
extern void     fpga_fifo_read_burst(uint8_t *dst, size_t len);

// Platform hooks (provided by board startup / TinyUSB port)
extern void     board_clock_gpio_init(void);
extern void     uart1_printf(const char *fmt, ...);
extern int      gpio_get_fpga_irq(void);
extern void     gpio_set_mcu_stat(int level);
extern void     usbhs_bulk_in_send(uint8_t ep, const uint8_t *buf, size_t len);

static uint8_t rx_pkt_buf[512];

int burningbridge_bringup_main(const uint8_t *fpga_bitstream, size_t fpga_bitstream_len) {
    board_clock_gpio_init();
    gpio_set_mcu_stat(0);

    // 1. Optional Phase-2 Slave-SPI FPGA boot from MCU flash
    if (fpga_bitstream && fpga_bitstream_len > 0) {
        if (ice40_load_bitstream(fpga_bitstream, fpga_bitstream_len) != 0) {
            uart1_printf("[ERR] iCE40 CDONE failed to assert\r\n");
            return -1;
        }
    }

    // 2. Initialize 8-bit FSMC (with FSMC_NADV disabled on PB7/USBHS_DP)
    fsmc_fpga_init();
    uint8_t magic = fpga_csr_read(BB_CSR_MAGIC);
    if (magic != 0x42U) {
        uart1_printf("[ERR] FSMC CSR magic mismatch: 0x%02X (expected 0x42)\r\n", magic);
        return -2;
    }

    // 3. Read TSB41AB2 PHY Register 0 (Physical_ID / R / PS / CPS) over LREQ
    uint8_t phy_reg0 = 0;
    if (fpga_phy_reg_read(0, &phy_reg0) == 0) {
        uart1_printf("[OK] TSB41AB2 PHY Reg 0 = 0x%02X, CYCLE_TIME = 0x%08lX\r\n",
                     phy_reg0, (unsigned long)fpga_read_cycle_time());
    }
    gpio_set_mcu_stat(1);

    // 4. Main packet pump: drain iCE40 SPRAM RX FIFO into USB 2.0 HS Bulk EP1 IN
    for (;;) {
        if (gpio_get_fpga_irq()) {
            uint16_t avail = fpga_rx_fifo_count();
            while (avail > 0) {
                uint16_t chunk = (avail > sizeof(rx_pkt_buf)) ? sizeof(rx_pkt_buf) : avail;
                fpga_fifo_read_burst(rx_pkt_buf, chunk);
                usbhs_bulk_in_send(1, rx_pkt_buf, chunk);
                avail = (uint16_t)(avail - chunk);
            }
        }
    }
}
