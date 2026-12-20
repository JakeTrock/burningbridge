// fw_phy_integrated Pin Map for U5 (CH32V307VCT6 LQFP-100)
// Verified 1:1 against fw_phy_integrated.kicad_pcb and CH32V20x_30xDS0.PDF v3.9
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include <stdint.h>

// 1. SWD Debug (Dedicated — never conflicts with USB 2.0 HS)
//    PA13 (Pin 72) = SWDIO
//    PA14 (Pin 76) = SWCLK

// 2. USB 2.0 High-Speed (480 Mbps built-in PHY -> J9 USB-C via D8 SRV05-4)
//    PB6  (Pin 92) = USBHS_DM
//    PB7  (Pin 93) = USBHS_DP
//    CRITICAL: Must set AFIO->PCFR2 |= (1U << 10) (FSMC_NADV disable) before enabling
//    FSMC so PB7 (FSMC_NADV default) is never toggled by FSMC strobes!
#define AFIO_PCFR2_FSMC_NADV_DIS  (1U << 10)

// 3. Debug UART (J10 Pin 5)
//    PA9  (Pin 68) = USART1_TX (115200 8N1)

// 4. iCE40UP5K-SG48ITR Control, Status LEDs & Rev 2 Power/Flash Sense
//    PA0  (Pin 23) = FPGA_IRQ    (Input, active-high when RX FIFO non-empty)
//    PA1  (Pin 24) = CRESET_B    (Output push-pull, active-low FPGA reset)
//    PA2  (Pin 25) = CDONE       (Input, high ~3.15V when iCE40 config complete)
//    PA3  (Pin 26) = MCU_STAT    (Output, DATA IN USB 2.0 I/O blink LED D7 via R43 1k)
//    PA4  (Pin 29) = PD_PG_N     (Input pull-up, CH224A PG active-low when 12V/9V PD ok)
//    PA5  (Pin 30) = PWR_IN_LED  (Output, POWER IN adequacy LED D9 via R49 1k: solid=OK, blink=LOW)
//    PC0  (Pin 15) = VP_EXT_SNS  (ADC1_IN10, 100k/10k 11:1 divider on J6 VP_EXT_IN)
//    PB2  (Pin 37) = FLASH_BTN   (Input pull-down, SW1 single-button live USB ISP entry + BOOT0 via D13)
#define PIN_FPGA_IRQ_PORT   GPIOA
#define PIN_FPGA_IRQ_BIT    0
#define PIN_CRESET_B_PORT   GPIOA
#define PIN_CRESET_B_BIT    1
#define PIN_CDONE_PORT      GPIOA
#define PIN_CDONE_BIT       2
#define PIN_MCU_STAT_PORT   GPIOA
#define PIN_MCU_STAT_BIT    3
#define PIN_PD_PG_N_PORT    GPIOA
#define PIN_PD_PG_N_BIT     4
#define PIN_PWR_IN_LED_PORT GPIOA
#define PIN_PWR_IN_LED_BIT  5
#define PIN_VP_SNS_PORT     GPIOC
#define PIN_VP_SNS_BIT      0
#define PIN_VP_SNS_ADC_CH   10U
#define PIN_FLASH_BTN_PORT  GPIOB
#define PIN_FLASH_BTN_BIT   2

// 5. iCE40UP5K-SG48ITR Slave-SPI Configuration Bus (SPI2 on Bank B)
//    PB12 (Pin 51) = SPI2_NSS  -> U3 Pin 16 (IOB_35B_SPI_SS_B)
//    PB13 (Pin 52) = SPI2_SCK  -> U3 Pin 15 (IOB_34A_SPI_SCK)
//    PB14 (Pin 53) = SPI2_MISO -> U3 Pin 14 (IOB_32A_SPI_SO)
//    PB15 (Pin 54) = SPI2_MOSI -> U3 Pin 17 (IOB_33B_SPI_SI)
#define PIN_SPI_SS_B_PORT   GPIOB
#define PIN_SPI_SS_B_BIT    12
#define PIN_SPI_SCK_PORT    GPIOB
#define PIN_SPI_SCK_BIT     13
#define PIN_SPI_SO_PORT     GPIOB
#define PIN_SPI_SO_BIT      14
#define PIN_SPI_SI_PORT     GPIOB
#define PIN_SPI_SI_BIT      15

// 6. 8-Bit Asynchronous FSMC Bus (Bank 1 NE1: 0x6000_0000 CSR, 0x6001_0000 FIFO)
//    PD14 (Pin 61) = FSMC_D0      PE7  (Pin 38) = FSMC_D4
//    PD15 (Pin 62) = FSMC_D1      PE8  (Pin 39) = FSMC_D5
//    PD0  (Pin 81) = FSMC_D2      PE9  (Pin 40) = FSMC_D6
//    PD1  (Pin 82) = FSMC_D3      PE10 (Pin 41) = FSMC_D7
//    PD4  (Pin 85) = FSMC_NOE
//    PD5  (Pin 86) = FSMC_NWE
//    PD7  (Pin 88) = FSMC_NE1
//    PD11 (Pin 58) = FSMC_A16
#define FPGA_FSMC_CSR_ADDR   ((volatile uint8_t *)0x60000000UL)
#define FPGA_FSMC_FIFO_ADDR  ((volatile uint8_t *)0x60010000UL)

// FPGA CSR Register Indices (written to *FPGA_FSMC_CSR_ADDR)
#define BB_CSR_MAGIC         0x00U  // Returns 0x42 ('B')
#define BB_CSR_STATUS        0x01U  // {bus_rst, lreq_busy, rx_rdy, lps, linkon, cna, 2'b00}
#define BB_CSR_PHY_ADDR      0x02U  // Last captured PHY register address
#define BB_CSR_PHY_DATA      0x03U  // Last captured PHY register value
#define BB_CSR_CYCLE_TIME0   0x04U  // 32-bit 24.576 MHz IEEE 1394 CYCLE_TIME (bytes 0..3)
#define BB_CSR_RX_COUNT_L    0x08U  // 16-bit RX FIFO byte count (low)
#define BB_CSR_RX_COUNT_H    0x09U  // 16-bit RX FIFO byte count (high)
#define BB_CSR_CMD_PHY_RD(r) (0x10U | ((r) & 0x0FU))

#endif // BOARD_PINS_H
