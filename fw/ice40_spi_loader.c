// Lattice iCE40UP5K-SG48ITR Slave-SPI Bitstream Loader for CH32V307VCT6 (SPI2)
// Follows Lattice FPGA-TN-02001-3.5 Section 13.2 (CPU Slave SPI Configuration Flow)
#include "board_pins.h"
#include <stddef.h>
#include <stdint.h>

// Hardware abstraction hooks (implemented by CH32V307 SPL / ch32fun runtime)
extern void gpio_set_creset_b(int level);
extern void gpio_set_spi_ss_b(int level);
extern int  gpio_get_cdone(void);
extern void spi2_write_bytes(const uint8_t *buf, size_t len);
extern void delay_us(uint32_t us);

int ice40_load_bitstream(const uint8_t *bitstream, size_t len) {
    static const uint8_t sync_preamble[4] = {0x7E, 0xAA, 0x99, 0x7E};
    uint8_t dummy_clks[16] = {0}; // 128 dummy clocks (>= 49 required by TN-02001)

    // 1. Drive CRESET_B=0 and SPI_SS_B=0 BEFORE releasing reset so U3 enters
    //    Slave-SPI mode cleanly (note R40 10k pull-up on SPI_SS_B).
    gpio_set_creset_b(0);
    gpio_set_spi_ss_b(0);
    delay_us(2); // >= 200 ns required by FPGA-TN-02001

    // 2. Release CRESET_B=1 while holding SPI_SS_B=0, then wait >= 1200 us
    //    for internal CRAM clear.
    gpio_set_creset_b(1);
    delay_us(1300);

    // 3. Toggle SPI_SS_B high for 8 dummy clocks, then low to shift bitstream
    gpio_set_spi_ss_b(1);
    spi2_write_bytes(dummy_clks, 1);
    gpio_set_spi_ss_b(0);

    // 4. Send synchronization preamble (if not already embedded) + full image
    if (len < 4 || bitstream[0] != 0x7E) {
        spi2_write_bytes(sync_preamble, sizeof(sync_preamble));
    }
    spi2_write_bytes(bitstream, len);

    // 5. Release SPI_SS_B=1 and clock >= 49 cycles (128 cycles sent) so CDONE
    //    goes high (~3.15V with R38=1k pull-up / R41=10k LED) and user PIOs release.
    gpio_set_spi_ss_b(1);
    spi2_write_bytes(dummy_clks, sizeof(dummy_clks));

    return gpio_get_cdone() ? 0 : -1;
}
