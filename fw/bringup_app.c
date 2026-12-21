// BurningBridge Standalone IEEE 1394a Cycle Master + IRM + AV/C Controller + HDV Streamer Firmware
// Target: U5 (WCH CH32V307VCT6 @ 96 MHz) + U3 (Lattice iCE40UP5K-SG48I) + U1 (TI TSB41AB2)
// 1. Clocks MCU to 96 MHz from Y3 (8.000 MHz HSE) & configures iCE40UP5K over SPI2
// 2. Configures 8-bit FSMC (AFIO_PCFR2 bit 10 disables FSMC_NADV on PB7 so USBHS_DP is untouched)
// 3. Arbitrates as IEEE 1394a Root (Cycle Master, 8.000 kHz hardware Cycle-Start) + Contender (IRM)
// 4. Answers IEEE 1394 CSR / Config ROM / IRM COMPARE_SWAP / IEC 61883-1 FCP_RESPONSE requests
// 5. Streams hardware-filtered 1080i HDV MPEG-2 TS packets from 64 KiB FPGA SPRAM -> 480 Mbps USB 2.0 HS

#include "ch32v30x.h"
#include "board_pins.h"
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "fpga_bitstream.h"

extern int      ice40_load_bitstream(const uint8_t *bitstream, size_t len);
extern void     fsmc_fpga_init(void);
extern uint8_t  fpga_csr_read(uint8_t idx);
extern uint16_t fpga_rx_fifo_count(void);
extern uint32_t fpga_read_cycle_time(void);
extern int      fpga_phy_reg_read(uint8_t reg_addr, uint8_t *val_out);
extern void     fpga_fifo_read_burst(uint8_t *dst, size_t len);

#define STK_CTLR   (*(volatile uint32_t *)0xE000F000UL)
#define STK_SR     (*(volatile uint32_t *)0xE000F004UL)
#define STK_CNTL   (*(volatile uint32_t *)0xE000F008UL)
#define STK_CNTH   (*(volatile uint32_t *)0xE000F00CUL)

static uint32_t g_sysclk_hz = 96000000UL;
static int      g_hse_ok    = 0;

static void systick_start_freerun(void) {
    STK_CTLR = 0;
    STK_CNTL = 0;
    STK_CNTH = 0;
    STK_CTLR = (1U << 2) | (1U << 0); // HCLK/1 free-running
}

static inline uint32_t ticks_now(void) {
    return STK_CNTL;
}

void delay_us(uint32_t us) {
    uint32_t start = ticks_now();
    uint32_t ticks = us * (g_sysclk_hz / 1000000UL);
    while ((uint32_t)(ticks_now() - start) < ticks) {
        __asm__ volatile("nop");
    }
}

static void delay_ms(uint32_t ms) {
    while (ms--) delay_us(1000);
}

static void clock_init_96mhz(void) {
    RCC->CTLR |= RCC_HSION;
    RCC->CFGR0 &= 0xF0FF0000UL;
    RCC->CTLR &= 0xFEF6FFFFUL;
    RCC->CTLR &= 0xFFFBFFFFUL;
    RCC->CFGR0 &= 0xFF00FFFFUL;
    RCC->CTLR &= 0xEBFFFFFFUL;
    RCC->INTR  = 0x00FF0000UL;
    RCC->CFGR2 = 0x00000000UL;

    RCC->CTLR |= RCC_HSEON;
    uint32_t timeout = 0;
    while (((RCC->CTLR & RCC_HSERDY) == 0) && (timeout < 0x20000UL)) {
        timeout++;
    }

    if (RCC->CTLR & RCC_HSERDY) {
        g_hse_ok = 1;
        RCC->CFGR0 |= RCC_HPRE_DIV1 | RCC_PPRE2_DIV1 | RCC_PPRE1_DIV2;
        RCC->CFGR0 &= ~(RCC_PLLSRC | RCC_PLLXTPRE | RCC_PLLMULL);
        RCC->CFGR0 |= (RCC_PLLSRC_HSE | RCC_PLLMULL12_EXTEN);
    } else {
        g_hse_ok = 0;
        EXTEN->EXTEN_CTR |= EXTEN_PLL_HSI_PRE;
        RCC->CFGR0 |= RCC_HPRE_DIV1 | RCC_PPRE2_DIV1 | RCC_PPRE1_DIV2;
        RCC->CFGR0 &= ~(RCC_PLLSRC | RCC_PLLMULL);
        RCC->CFGR0 |= (RCC_PLLSRC_HSI_Div2 | RCC_PLLMULL12_EXTEN);
    }

    RCC->CTLR |= RCC_PLLON;
    while ((RCC->CTLR & RCC_PLLRDY) == 0) {}

    RCC->CFGR0 &= ~RCC_SW;
    RCC->CFGR0 |= RCC_SW_PLL;
    while ((RCC->CFGR0 & RCC_SWS) != 0x08U) {}

    g_sysclk_hz = 96000000UL;
    systick_start_freerun();
}

void gpio_set_creset_b(int level) {
    if (level) GPIOA->BSHR = (1U << 1);
    else       GPIOA->BCR  = (1U << 1);
}

void gpio_set_spi_ss_b(int level) {
    if (level) GPIOB->BSHR = (1U << 12);
    else       GPIOB->BCR  = (1U << 12);
}

int gpio_get_cdone(void) {
    return (GPIOA->INDR & (1U << 2)) ? 1 : 0;
}

int gpio_get_fpga_irq(void) {
    return (GPIOA->INDR & (1U << 0)) ? 1 : 0;
}

void gpio_set_mcu_stat(int level) {
    if (level) GPIOA->BSHR = (1U << 3);
    else       GPIOA->BCR  = (1U << 3);
}

static void gpio_set_pwr_in_led(int level) {
    if (level) GPIOA->BSHR = (1U << PIN_PWR_IN_LED_BIT);
    else       GPIOA->BCR  = (1U << PIN_PWR_IN_LED_BIT);
}

static int gpio_get_pd_pg_n(void) {
    return (GPIOA->INDR & (1U << PIN_PD_PG_N_BIT)) ? 1 : 0;
}

static int gpio_get_flash_btn(void) {
    return (GPIOB->INDR & (1U << PIN_FLASH_BTN_BIT)) ? 1 : 0;
}

static volatile uint8_t g_usb_io_pulse = 0;

// Reads J6 POWER IN voltage in mV via R53/R54 (100k/10k -> 11:1 divider on PC0 / ADC1_IN10)
static uint32_t adc1_read_vp_mv(void) {
    ADC1->RSQR1  = 0;
    ADC1->RSQR3  = PIN_VP_SNS_ADC_CH;
    ADC1->STATR &= ~(1U << 1);               // clear EOC
    ADC1->CTLR2 |= (1U << 22) | (1U << 0);   // SWSTART | ADON
    uint32_t guard = 4000U;
    while (((ADC1->STATR & (1U << 1)) == 0) && --guard) {}
    uint32_t raw = ADC1->RDATAR & 0x0FFFU;
    return (raw * 36300UL) / 4095UL;         // 3300 mV * 11 = 36300 mV full-scale
}

static void jump_to_wch_usb_bootloader(void) {
    gpio_set_mcu_stat(1);
    gpio_set_pwr_in_led(1);
    USBHSD->CONTROL = 0;                     // drop USB 2.0 HS pull-up so host re-enumerates
    delay_ms(30);
    __asm__ volatile("csrci mstatus, 0x8");  // disable global IRQs
    STK_CTLR = 0;
    void (*rom_isp)(void) = (void (*)(void))0x1FFF8000UL;
    rom_isp();
    for (;;) {}
}

void spi2_write_bytes(const uint8_t *buf, size_t len) {
    for (size_t i = 0; i < len; ++i) {
        while ((SPI2->STATR & SPI_I2S_FLAG_TXE) == 0) {}
        SPI2->DATAR = buf[i];
    }
    while (SPI2->STATR & SPI_I2S_FLAG_BSY) {}
    (void)SPI2->DATAR;
}

static void uart1_putc(char c) {
    while ((USART1->STATR & USART_FLAG_TXE) == 0) {}
    USART1->DATAR = (uint8_t)c;
}

static void uart1_puts(const char *s) {
    while (*s) uart1_putc(*s++);
}

static void board_periph_pins_init(void) {
    RCC_APB2PeriphClockCmd(
        RCC_APB2Periph_AFIO | RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
        RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOD | RCC_APB2Periph_GPIOE |
        RCC_APB2Periph_ADC1 | RCC_APB2Periph_USART1,
        ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);
    RCC->CFGR0 = (RCC->CFGR0 & ~(3U << 14)) | RCC_PCLK2_Div8; // 12 MHz ADC1 clock

    AFIO->PCFR2 |= AFIO_PCFR2_FSMC_NADV_DIS;

    GPIO_InitTypeDef io = {0};
    io.GPIO_Pin   = GPIO_Pin_0;
    io.GPIO_Mode  = GPIO_Mode_IPD;
    GPIO_Init(GPIOA, &io);

    io.GPIO_Pin   = GPIO_Pin_2;
    io.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &io);

    io.GPIO_Pin   = GPIO_Pin_4;
    io.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &io);

    GPIOA->BSHR   = (1U << 1);
    io.GPIO_Pin   = GPIO_Pin_1 | GPIO_Pin_3 | GPIO_Pin_5;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOA, &io);

    io.GPIO_Pin   = GPIO_Pin_0;
    io.GPIO_Mode  = GPIO_Mode_AIN;
    GPIO_Init(GPIOC, &io);

    io.GPIO_Pin   = GPIO_Pin_2;
    io.GPIO_Mode  = GPIO_Mode_IPD;
    GPIO_Init(GPIOB, &io);

    ADC1->CTLR1   = 0;
    ADC1->CTLR2   = (1U << 20) | (7U << 17) | (1U << 0); // EXTTRIG | SWSTART | ADON
    ADC1->SAMPTR1 = (7U << 0);                           // Ch 10 = 239.5 cycles
    delay_us(10);
    ADC1->CTLR2  |= (1U << 3);                           // RSTCAL
    for (uint32_t g = 4000; (ADC1->CTLR2 & (1U << 3)) && g; --g) {}
    ADC1->CTLR2  |= (1U << 2);                           // CAL
    for (uint32_t g = 8000; (ADC1->CTLR2 & (1U << 2)) && g; --g) {}

    io.GPIO_Pin   = GPIO_Pin_9;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &io);

    USART_InitTypeDef us = {0};
    us.USART_BaudRate            = 115200;
    us.USART_WordLength          = USART_WordLength_8b;
    us.USART_StopBits            = USART_StopBits_1;
    us.USART_Parity              = USART_Parity_No;
    us.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    us.USART_Mode                = USART_Mode_Tx;
    USART_Init(USART1, &us);
    USART_Cmd(USART1, ENABLE);

    GPIOB->BSHR   = (1U << 12);
    io.GPIO_Pin   = GPIO_Pin_12;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOB, &io);

    io.GPIO_Pin   = GPIO_Pin_13 | GPIO_Pin_15;
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &io);

    io.GPIO_Pin   = GPIO_Pin_14;
    io.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &io);

    SPI_InitTypeDef sp = {0};
    sp.SPI_Direction         = SPI_Direction_2Lines_FullDuplex;
    sp.SPI_Mode              = SPI_Mode_Master;
    sp.SPI_DataSize          = SPI_DataSize_8b;
    sp.SPI_CPOL              = SPI_CPOL_High;
    sp.SPI_CPHA              = SPI_CPHA_2Edge;
    sp.SPI_NSS               = SPI_NSS_Soft;
    sp.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_4;
    sp.SPI_FirstBit          = SPI_FirstBit_MSB;
    sp.SPI_CRCPolynomial     = 7;
    SPI_Init(SPI2, &sp);
    SPI_Cmd(SPI2, ENABLE);
}

static void fsmc_pins_enable_after_fpga_boot(void) {
    GPIO_InitTypeDef io = {0};
    io.GPIO_Speed = GPIO_Speed_50MHz;
    io.GPIO_Mode  = GPIO_Mode_AF_PP;
    io.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_4 | GPIO_Pin_5 |
                  GPIO_Pin_7 | GPIO_Pin_11 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOD, &io);
    io.GPIO_Pin = GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_Init(GPIOE, &io);
}

static void fsmc_pins_float_for_fpga_reload(void) {
    GPIO_InitTypeDef io = {0};
    io.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    io.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_4 | GPIO_Pin_5 |
                  GPIO_Pin_7 | GPIO_Pin_11 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOD, &io);
    io.GPIO_Pin = GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10;
    GPIO_Init(GPIOE, &io);
}

static inline void fpga_csr_cmd(uint8_t cmd) {
    *FPGA_FSMC_CSR_ADDR = cmd;
    for (volatile int i = 0; i < 8; ++i) {}
}

static uint32_t fpga_read_u32_csr(uint8_t base_idx) {
    uint32_t b0 = fpga_csr_read(base_idx + 0);
    uint32_t b1 = fpga_csr_read(base_idx + 1);
    uint32_t b2 = fpga_csr_read(base_idx + 2);
    uint32_t b3 = fpga_csr_read(base_idx + 3);
    return b0 | (b1 << 8) | (b2 << 16) | (b3 << 24);
}

static void fpga_phy_reg_write(uint8_t reg_addr, uint8_t val) {
    fpga_csr_cmd((uint8_t)(0x20U | (reg_addr & 0x0FU)));
    fpga_csr_cmd(val);
    delay_us(25);
}

// ============================================================================
// IEEE 1394-1995 CRC-32, IEEE 1212 Config ROM, IRM & Async Responder
// ============================================================================
static uint32_t crc32_ieee1394(const uint8_t *data, size_t len) {
    uint32_t crc = 0xFFFFFFFFUL;
    for (size_t k = 0; k < len; ++k) {
        uint8_t b = data[k];
        for (int i = 7; i >= 0; --i) {
            uint32_t fb = ((crc >> 31) & 1UL) ^ ((uint32_t)(b >> i) & 1UL);
            crc = (crc << 1) ^ (fb ? 0x04C11DB7UL : 0UL);
        }
    }
    return ~crc;
}

static uint16_t crc16_ieee1212(const uint32_t *quads, size_t n) {
    uint32_t crc = 0;
    for (size_t q = 0; q < n; ++q) {
        uint32_t data = quads[q];
        for (int shift = 28; shift >= 0; shift -= 4) {
            uint32_t sum = ((crc >> 12) ^ (data >> shift)) & 0xFU;
            crc = ((crc << 4) ^ (sum << 12) ^ (sum << 5) ^ sum) & 0xFFFFU;
        }
    }
    return (uint16_t)crc;
}

static inline uint32_t rd_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8)  | (uint32_t)p[3];
}

static inline void wr_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)v;
}

static uint16_t g_local_node_id    = 0xFFC0U;
static uint8_t  g_is_root          = 0;
static uint32_t g_irm_bm_id        = 0x0000003FUL;
static uint32_t g_irm_bw           = 4915UL;
static uint32_t g_irm_ch_hi        = 0xFFFFFFFFUL;
static uint32_t g_irm_ch_lo        = 0xFFFFFFFFUL;
static uint32_t g_state_csr        = 0x00000100UL; // cmstr=1
static uint32_t g_split_to_hi      = 0x00000000UL;
static uint32_t g_split_to_lo      = 0x03200000UL; // 100 ms default
static uint32_t g_ipcr0            = 0x803F0000UL;
static uint32_t g_config_rom[8];

static uint32_t g_bus_reset_cnt    = 0;
static uint32_t g_async_req_served = 0;

static uint8_t  g_async_resp[64];
static uint8_t  g_async_resp_len   = 0;
static uint8_t  g_async_resp_seq   = 0;

static uint8_t  g_fcp_resp[48];
static uint8_t  g_fcp_resp_len     = 0;
static uint8_t  g_fcp_resp_seq     = 0;

static void build_config_rom(void) {
    // Bus Info Block: irmc=1, cmc=1, isc=1, cyc_clk_acc=100, max_rec=4 (32B async), gen=1, spd=S400
    g_config_rom[1] = 0x31333934UL; // "1394"
    g_config_rom[2] = 0xE0644012UL;
    g_config_rom[3] = 0x00424201UL; // BurningBridge vendor OUI + chip hi
    g_config_rom[4] = 0x20261220UL; // GUID lo
    g_config_rom[0] = (4UL << 24) | (4UL << 16) | (uint32_t)crc16_ieee1212(&g_config_rom[1], 4);

    // Minimal Root Directory
    g_config_rom[6] = 0x03004242UL; // Module_Vendor_Id
    g_config_rom[7] = 0x0C0083C0UL; // Node_Capabilities
    g_config_rom[5] = (2UL << 16) | (uint32_t)crc16_ieee1212(&g_config_rom[6], 2);
}

static int fpga_async_tx_packet(const uint8_t *pkt, uint8_t len, uint8_t speed) {
    if (len == 0 || len > 64) return -1;
    uint32_t t0 = ticks_now();
    while ((fpga_csr_read(0x3CU) & 0x10U) != 0) { // wait while user_tx_busy_flag
        if ((uint32_t)(ticks_now() - t0) > (g_sysclk_hz / 50)) return -2; // 20 ms timeout
    }
    fpga_csr_cmd(0xE8U); // Clear TX write pointer
    for (uint8_t i = 0; i < len; ++i) {
        fpga_csr_cmd(0xE9U);
        fpga_csr_cmd(pkt[i]);
    }
    uint8_t kick = (speed == 0) ? 0xEAU : ((speed == 1) ? 0xEBU : 0xECU);
    fpga_csr_cmd(kick);
    return 0;
}

static uint8_t csr_read_quadlet(uint16_t off_hi, uint32_t off_lo, uint32_t *val_out) {
    if (off_hi != 0xFFFFU || (off_lo & 0xFFFF0000UL) != 0xF0000000UL) {
        *val_out = 0;
        return 7; // resp_address_error
    }
    uint16_t low = (uint16_t)(off_lo & 0xFFFFU);
    if (low >= 0x0400U && low < 0x0420U && ((low & 3U) == 0)) {
        *val_out = g_config_rom[(low - 0x0400U) >> 2];
        return 0;
    }
    if (low >= 0x0420U && low < 0x0800U) {
        *val_out = 0;
        return 0;
    }
    switch (low) {
        case 0x0000U:
        case 0x0004U: *val_out = g_state_csr; return 0;
        case 0x0008U: *val_out = ((uint32_t)g_local_node_id << 16); return 0;
        case 0x0018U: *val_out = g_split_to_hi; return 0;
        case 0x001CU: *val_out = g_split_to_lo; return 0;
        case 0x0200U: *val_out = fpga_read_cycle_time(); return 0;
        case 0x021CU: *val_out = g_irm_bm_id; return 0;
        case 0x0220U: *val_out = g_irm_bw; return 0;
        case 0x0224U: *val_out = g_irm_ch_hi; return 0;
        case 0x0228U: *val_out = g_irm_ch_lo; return 0;
        case 0x0900U: *val_out = 0x80000000UL; return 0; // oMPR: 0 output plugs
        case 0x0980U: *val_out = 0x82FF0001UL; return 0; // iMPR: S400, 1 input plug
        case 0x0984U: *val_out = g_ipcr0; return 0;
        default:
            *val_out = 0;
            return 7;
    }
}

static void update_1394_port_io_led_mask(void) {
    // TSB41AB2 Reg 7 selects Port 0 (J1 = 1394 1) or Port 1 (J2 = 1394 2);
    // Reg 8 bit 2 (Con) / bit 5..4 (BStat != 11) indicates active peer connection on that port.
    uint8_t mask = 0;
    for (uint8_t p = 0; p < 2; ++p) {
        uint8_t r8 = 0;
        fpga_phy_reg_write(7, p);
        if (fpga_phy_reg_read(8, &r8) == 0 && (r8 & 0x04U) != 0) {
            mask |= (uint8_t)(1U << p);
        }
    }
    fpga_csr_cmd((uint8_t)(0xF0U | (mask ? mask : 0x03U)));
}

static void sync_1394_bus_reset_state(void) {
    fpga_csr_cmd(0xE5U); // Clear bus_rst_latched
    uint8_t r0 = 0;
    if (fpga_phy_reg_read(0, &r0) == 0) {
        uint8_t phys_id = (uint8_t)((r0 >> 2) & 0x3FU);
        g_is_root       = (uint8_t)((r0 >> 1) & 0x01U);
        g_local_node_id = (uint16_t)(0xFFC0U | phys_id);
        fpga_csr_cmd(0xE6U);
        fpga_csr_cmd(phys_id);
    }
    // Per IEEE 1394-1995, reset IRM resources on every bus reset
    g_irm_bm_id = 0x0000003FUL;
    g_irm_bw    = 4915UL;
    g_irm_ch_hi = 0xFFFFFFFFUL;
    g_irm_ch_lo = 0xFFFFFFFFUL;
    g_bus_reset_cnt++;

    update_1394_port_io_led_mask();
    fpga_csr_cmd(0x33U); // Enable hardware ImmReq Auto-Ack
    fpga_csr_cmd(g_is_root ? 0xE1U : 0xE0U); // Enable 8 kHz Cycle Master when Root
}

static void standalone_1394_init(void) {
    build_config_rom();
    fpga_csr_cmd(0x33U); // Enable hardware Auto-Ack
    fpga_csr_cmd(0xE3U); // Enable HDV non-empty Isoch filter + clear 64 KiB SPRAM FIFO
    fpga_csr_cmd(0xE4U); // Release Async RX mailbox
    fpga_csr_cmd(0x30U); // Clear wire-speed counters

    // Set TSB41AB2 LCTRL=1 (bit 7) + Contender=1 (bit 6) in Reg 4, and RHB=1 (bit 7) + IBR=1 (bit 6) in Reg 1
    uint8_t r4 = 0, r1 = 0;
    if (fpga_phy_reg_read(4, &r4) == 0) {
        fpga_phy_reg_write(4, (uint8_t)(r4 | 0xC0U));
    } else {
        fpga_phy_reg_write(4, 0xDFU);
    }
    if (fpga_phy_reg_read(1, &r1) == 0) {
        fpga_phy_reg_write(1, (uint8_t)((r1 & 0x3FU) | 0xC0U));
    } else {
        fpga_phy_reg_write(1, 0xFFU);
    }
    delay_ms(20); // Wait for 1394 bus reset + Tree-ID + Self-ID to settle
    sync_1394_bus_reset_state();
}

static void poll_1394_bus_and_async(void) {
    uint8_t ctrl = fpga_csr_read(0x3CU);

    // 1. Re-sync node ID & IRM resources after any external 1394 bus reset (cable hotplug / camera power-on)
    if (ctrl & 0x04U) {
        uint8_t st = fpga_csr_read(BB_CSR_STATUS);
        if ((st & 0x80U) == 0) { // Wait until PHY finishes bus reset state
            delay_ms(3);
            sync_1394_bus_reset_state();
        }
    }

    // 2. Service incoming Async packet in 64B FPGA mailbox
    if ((ctrl & 0x08U) == 0) return;

    uint8_t plen = fpga_csr_read(0x3DU);
    if (plen > 64) plen = 64;
    uint8_t pkt[64];
    for (uint8_t i = 0; i < plen; ++i) {
        pkt[i] = fpga_csr_read((uint8_t)(0x40U + i));
    }
    uint8_t rx_spd = (uint8_t)(fpga_csr_read(BB_CSR_STATUS) & 0x03U);
    if (rx_spd > 2) rx_spd = 2;
    fpga_csr_cmd(0xE4U); // Release mailbox immediately

    if (plen < 16) return;

    uint16_t dst_id = ((uint16_t)pkt[0] << 8) | pkt[1];
    uint8_t  tl     = (uint8_t)(pkt[2] & 0xFCU);
    uint8_t  tcode  = (uint8_t)((pkt[3] >> 4) & 0x0FU);
    uint16_t src_id = ((uint16_t)pkt[4] << 8) | pkt[5];

    // Async responses to host-initiated requests (already ack_complete'd in hardware!)
    if (tcode == 0x2U || tcode == 0x6U || tcode == 0x7U || tcode == 0xBU) {
        memcpy(g_async_resp, pkt, plen);
        g_async_resp_len = plen;
        g_async_resp_seq++;
        return;
    }

    // Broadcast requests never take an Async response
    if ((dst_id & 0x3FU) == 0x3FU) return;

    uint16_t off_hi = ((uint16_t)pkt[6] << 8) | pkt[7];
    uint32_t off_lo = rd_be32(&pkt[8]);
    uint8_t  resp[64];

    if (tcode == 0x4U) {
        // Read Quadlet Request -> Read Quadlet Response (tcode 0x6, 20B)
        uint32_t qval = 0;
        uint8_t rcode = csr_read_quadlet(off_hi, off_lo, &qval);
        resp[0] = (uint8_t)(src_id >> 8);
        resp[1] = (uint8_t)src_id;
        resp[2] = tl;
        resp[3] = 0x60U;
        resp[4] = (uint8_t)(g_local_node_id >> 8);
        resp[5] = (uint8_t)g_local_node_id;
        resp[6] = (uint8_t)(rcode << 4);
        resp[7] = 0x00U;
        wr_be32(&resp[8], 0);
        wr_be32(&resp[12], qval);
        wr_be32(&resp[16], crc32_ieee1394(resp, 16));
        fpga_async_tx_packet(resp, 20, rx_spd);
        g_async_req_served++;
    } else if (tcode == 0x5U) {
        // Read Block Request -> Read Block Response (tcode 0x7)
        uint16_t req_len = ((uint16_t)pkt[12] << 8) | pkt[13];
        resp[0] = (uint8_t)(src_id >> 8);
        resp[1] = (uint8_t)src_id;
        resp[2] = tl;
        resp[3] = 0x70U;
        resp[4] = (uint8_t)(g_local_node_id >> 8);
        resp[5] = (uint8_t)g_local_node_id;
        resp[7] = 0x00U;
        wr_be32(&resp[8], 0);

        if (req_len > 0 && req_len <= 32 && ((req_len & 3U) == 0) &&
            off_hi == 0xFFFFU && (off_lo & 0xFFFFFC00UL) == 0xF0000400UL) {
            resp[6]  = 0x00U; // resp_complete
            resp[12] = 0x00U;
            resp[13] = (uint8_t)req_len;
            resp[14] = 0x00U;
            resp[15] = 0x00U;
            wr_be32(&resp[16], crc32_ieee1394(resp, 16));
            for (uint16_t off = 0; off < req_len; off += 4) {
                uint32_t qv = 0;
                csr_read_quadlet(off_hi, off_lo + off, &qv);
                wr_be32(&resp[20 + off], qv);
            }
            wr_be32(&resp[20 + req_len], crc32_ieee1394(&resp[20], req_len));
            fpga_async_tx_packet(resp, (uint8_t)(24 + req_len), rx_spd);
        } else {
            // Return resp_type_error (6) with data_length=0 so peer falls back to quadlet reads
            resp[6] = 0x60U;
            wr_be32(&resp[12], 0);
            wr_be32(&resp[16], crc32_ieee1394(resp, 16));
            fpga_async_tx_packet(resp, 20, rx_spd);
        }
        g_async_req_served++;
    } else if (tcode == 0x9U && plen >= 32) {
        // Lock Request -> Lock Response (tcode 0xB, 28B)
        uint16_t dlen = ((uint16_t)pkt[12] << 8) | pkt[13];
        uint16_t ext  = ((uint16_t)pkt[14] << 8) | pkt[15];
        uint32_t *target = NULL;
        if (off_hi == 0xFFFFU && (off_lo & 0xFFFF0000UL) == 0xF0000000UL) {
            switch ((uint16_t)(off_lo & 0xFFFFU)) {
                case 0x021CU: target = &g_irm_bm_id; break;
                case 0x0220U: target = &g_irm_bw;    break;
                case 0x0224U: target = &g_irm_ch_hi; break;
                case 0x0228U: target = &g_irm_ch_lo; break;
                case 0x0984U: target = &g_ipcr0;     break;
                default: break;
            }
        }
        resp[0] = (uint8_t)(src_id >> 8);
        resp[1] = (uint8_t)src_id;
        resp[2] = tl;
        resp[3] = 0xB0U;
        resp[4] = (uint8_t)(g_local_node_id >> 8);
        resp[5] = (uint8_t)g_local_node_id;
        resp[7] = 0x00U;
        wr_be32(&resp[8], 0);

        if (target != NULL && ext == 0x0002U && dlen == 8U) {
            uint32_t arg_v  = rd_be32(&pkt[20]);
            uint32_t data_v = rd_be32(&pkt[24]);
            uint32_t old_v  = *target;
            if (old_v == arg_v) {
                if (target == &g_irm_bm_id) *target = data_v & 0x3FUL;
                else if (target == &g_irm_bw) *target = data_v & 0x1FFFUL;
                else *target = data_v;
            }
            resp[6]  = 0x00U;
            resp[12] = 0x00U;
            resp[13] = 0x04U;
            resp[14] = 0x00U;
            resp[15] = 0x02U;
            wr_be32(&resp[16], crc32_ieee1394(resp, 16));
            wr_be32(&resp[20], old_v);
            wr_be32(&resp[24], crc32_ieee1394(&resp[20], 4));
            fpga_async_tx_packet(resp, 28, rx_spd);
        } else {
            resp[6] = (target == NULL) ? 0x70U : 0x60U;
            wr_be32(&resp[12], 0);
            wr_be32(&resp[16], crc32_ieee1394(resp, 16));
            fpga_async_tx_packet(resp, 20, rx_spd);
        }
        g_async_req_served++;
    } else if (tcode == 0x0U || tcode == 0x1U) {
        // Write Quadlet / Write Block Request -> Write Response (tcode 0x2, 16B)
        uint8_t rcode = 0;
        if (off_hi == 0xFFFFU && (off_lo & 0xFFFF0000UL) == 0xF0000000UL) {
            uint16_t low = (uint16_t)(off_lo & 0xFFFFU);
            if (low >= 0x0D00U && low < 0x0F00U) {
                // IEC 61883-1 FCP_RESPONSE from camcorder!
                if (tcode == 0x0U && plen >= 16) {
                    memcpy(g_fcp_resp, &pkt[12], 4);
                    g_fcp_resp_len = 4;
                    g_fcp_resp_seq++;
                } else if (tcode == 0x1U && plen >= 24) {
                    uint16_t dlen = ((uint16_t)pkt[12] << 8) | pkt[13];
                    if (dlen > (uint16_t)(plen - 24U)) dlen = (uint16_t)(plen - 24U);
                    if (dlen > sizeof(g_fcp_resp)) dlen = sizeof(g_fcp_resp);
                    memcpy(g_fcp_resp, &pkt[20], dlen);
                    g_fcp_resp_len = (uint8_t)dlen;
                    g_fcp_resp_seq++;
                }
            } else if (tcode == 0x0U && plen >= 16) {
                uint32_t wv = rd_be32(&pkt[12]);
                if (low == 0x0000U) g_state_csr &= ~wv;
                else if (low == 0x0004U) g_state_csr |= wv;
                else if (low == 0x0018U) g_split_to_hi = wv & 7UL;
                else if (low == 0x001CU) g_split_to_lo = wv & 0xFFF80000UL;
                else if (low == 0x0984U) g_ipcr0 = wv;
            }
        }
        resp[0] = (uint8_t)(src_id >> 8);
        resp[1] = (uint8_t)src_id;
        resp[2] = tl;
        resp[3] = 0x20U;
        resp[4] = (uint8_t)(g_local_node_id >> 8);
        resp[5] = (uint8_t)g_local_node_id;
        resp[6] = (uint8_t)(rcode << 4);
        resp[7] = 0x00U;
        wr_be32(&resp[8], 0);
        wr_be32(&resp[12], crc32_ieee1394(resp, 12));
        fpga_async_tx_packet(resp, 16, rx_spd);
        g_async_req_served++;
    }
}

// ============================================================================
// Polled USB 2.0 High-Speed CDC-ACM Device on J9 (PB6/PB7 USBHS, Double-Buffered)
// ============================================================================
#include "ch32v30x_usb.h"

#define EP0_SIZE       64
#define EP2_HS_SIZE    512
#define EP2_FS_SIZE    64
#define EP3_SIZE       64

static __attribute__((aligned(4))) uint8_t ep0_buf[EP0_SIZE];
static __attribute__((aligned(4))) uint8_t ep2_rx_buf[EP2_HS_SIZE];
static __attribute__((aligned(4))) uint8_t ep2_tx_buf[2][EP2_HS_SIZE];
static __attribute__((aligned(4))) uint8_t ep3_tx_buf[EP3_SIZE];

static const uint8_t *usb_descr_ptr = NULL;
static uint8_t  usb_req_code = 0;
static uint8_t  usb_req_type = 0;
static uint16_t usb_req_val  = 0;
static uint16_t usb_req_len  = 0;
static uint8_t  usb_dev_addr = 0;
static uint8_t  usb_dev_cfg  = 0;
static uint8_t  usb_speed    = 0;
static volatile uint8_t  usb_enum_ok    = 0;
static volatile uint8_t  ep2_tx_busy    = 0;
static uint8_t           ep2_dma_sel    = 0;
static uint8_t           ep2_stage_ready = 0;
static uint16_t          ep2_stage_len  = 0;
static uint32_t          g_last_usb_tx_tick = 0;
static volatile uint8_t  host_rx_ready = 0;
static volatile uint16_t host_rx_len   = 0;
static uint8_t  host_cmd_buf[EP2_HS_SIZE];
static uint8_t  line_coding[7] = {0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08};

static const uint8_t dev_descr[] = {
    0x12, 0x01, 0x00, 0x02,
    0x02, 0x00, 0x00, EP0_SIZE,
    0x86, 0x1A, 0x0C, 0xFE,
    0x00, 0x01, 0x01, 0x02, 0x03, 0x01
};

static const uint8_t cfg_descr_hs[] = {
    0x09, 0x02, 0x43, 0x00, 0x02, 0x01, 0x00, 0x80, 0xFA,
    0x09, 0x04, 0x00, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,
    0x05, 0x24, 0x00, 0x10, 0x01,
    0x05, 0x24, 0x01, 0x00, 0x01,
    0x04, 0x24, 0x02, 0x02,
    0x05, 0x24, 0x06, 0x00, 0x01,
    0x07, 0x05, 0x83, 0x03, EP3_SIZE, 0x00, 0x08,
    0x09, 0x04, 0x01, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,
    0x07, 0x05, 0x02, 0x02, (uint8_t)EP2_HS_SIZE, (uint8_t)(EP2_HS_SIZE >> 8), 0x00,
    0x07, 0x05, 0x82, 0x02, (uint8_t)EP2_HS_SIZE, (uint8_t)(EP2_HS_SIZE >> 8), 0x00,
};

static const uint8_t cfg_descr_fs[] = {
    0x09, 0x02, 0x43, 0x00, 0x02, 0x01, 0x00, 0x80, 0xFA,
    0x09, 0x04, 0x00, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,
    0x05, 0x24, 0x00, 0x10, 0x01,
    0x05, 0x24, 0x01, 0x00, 0x01,
    0x04, 0x24, 0x02, 0x02,
    0x05, 0x24, 0x06, 0x00, 0x01,
    0x07, 0x05, 0x83, 0x03, EP3_SIZE, 0x00, 0x08,
    0x09, 0x04, 0x01, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,
    0x07, 0x05, 0x02, 0x02, EP2_FS_SIZE, 0x00, 0x00,
    0x07, 0x05, 0x82, 0x02, EP2_FS_SIZE, 0x00, 0x00,
};

static const uint8_t qual_descr[] = {
    0x0A, 0x06, 0x00, 0x02, 0x02, 0x00, 0x00, EP0_SIZE, 0x01, 0x00
};

static uint8_t osc_descr[sizeof(cfg_descr_hs)];
static const uint8_t str_lang[] = {0x04, 0x03, 0x09, 0x04};
static const uint8_t str_mfg[]  = {
    28, 0x03,
    'B',0,'u',0,'r',0,'n',0,'i',0,'n',0,'g',0,'B',0,'r',0,'i',0,'d',0,'g',0,'e',0
};
static const uint8_t str_prod[] = {
    40, 0x03,
    'B',0,'u',0,'r',0,'n',0,'i',0,'n',0,'g',0,'B',0,'r',0,'i',0,'d',0,'g',0,'e',0,
    ' ',0,'F',0,'W',0,'4',0,'0',0,'0',0
};
static const uint8_t str_ser[]  = {
    18, 0x03, 'B',0,'B',0,'-',0,'R',0,'E',0,'V',0,'1',0,'A',0
};

static void usbhs_endpoints_reset(void) {
    USBHSD->ENDP_CONFIG  = USBHS_UEP3_T_EN | USBHS_UEP2_T_EN | USBHS_UEP2_R_EN;
    USBHSD->UEP0_MAX_LEN = EP0_SIZE;
    USBHSD->UEP2_MAX_LEN = EP2_HS_SIZE;
    USBHSD->UEP3_MAX_LEN = EP3_SIZE;

    USBHSD->UEP0_DMA     = (uint32_t)ep0_buf;
    USBHSD->UEP2_RX_DMA  = (uint32_t)ep2_rx_buf;
    USBHSD->UEP2_TX_DMA  = (uint32_t)ep2_tx_buf[0];
    USBHSD->UEP3_TX_DMA  = (uint32_t)ep3_tx_buf;

    USBHSD->UEP0_TX_LEN  = 0;
    USBHSD->UEP0_TX_CTRL = USBHS_UEP_T_RES_NAK;
    USBHSD->UEP0_RX_CTRL = USBHS_UEP_R_RES_ACK;

    USBHSD->UEP2_TX_LEN  = 0;
    USBHSD->UEP2_TX_CTRL = USBHS_UEP_T_RES_NAK;
    USBHSD->UEP2_RX_CTRL = USBHS_UEP_R_RES_ACK;

    USBHSD->UEP3_TX_LEN  = 0;
    USBHSD->UEP3_TX_CTRL = USBHS_UEP_T_RES_NAK;
    ep2_tx_busy     = 0;
    ep2_dma_sel     = 0;
    ep2_stage_ready = 0;
    ep2_stage_len   = 0;
    host_rx_ready   = 0;
}

static void usbhs_cdc_init(void) {
    RCC_USBCLK48MConfig(RCC_USBCLK48MCLKSource_USBPHY);
    RCC_USBHSPLLCLKConfig(g_hse_ok ? RCC_HSBHSPLLCLKSource_HSE : RCC_HSBHSPLLCLKSource_HSI);
    RCC_USBHSConfig(RCC_USBPLL_Div2);
    RCC_USBHSPLLCKREFCLKConfig(RCC_USBHSPLLCKREFCLK_4M);
    RCC_USBHSPHYPLLALIVEcmd(ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_USBHS, ENABLE);

    USBHSD->CONTROL = USBHS_UC_CLR_ALL | USBHS_UC_RESET_SIE;
    delay_us(20);
    USBHSD->CONTROL &= ~USBHS_UC_RESET_SIE;
    USBHSD->HOST_CTRL = USBHS_UH_PHY_SUSPENDM;
    USBHSD->CONTROL = USBHS_UC_DMA_EN | USBHS_UC_INT_BUSY | USBHS_UC_SPEED_HIGH;
    USBHSD->INT_EN  = 0;
    usbhs_endpoints_reset();
    USBHSD->CONTROL |= USBHS_UC_DEV_PU_EN;
}

static void usbhs_poll(void) {
    uint8_t intflag = USBHSD->INT_FG;
    if (!intflag) return;
    uint8_t intst = USBHSD->INT_ST;

    if (intflag & USBHS_UIF_TRANSFER) {
        uint8_t tok = intst & USBHS_UIS_TOKEN_MASK;
        uint8_t ep  = intst & USBHS_UIS_ENDP_MASK;
        if (tok == USBHS_UIS_TOKEN_IN) {
            if (ep == 0) {
                if (usb_req_len == 0) {
                    USBHSD->UEP0_RX_CTRL = USBHS_UEP_R_TOG_DATA1 | USBHS_UEP_R_RES_ACK;
                }
                if ((usb_req_type & USB_REQ_TYP_MASK) == USB_REQ_TYP_STANDARD) {
                    if (usb_req_code == USB_GET_DESCRIPTOR && usb_req_len > 0) {
                        uint16_t len = (usb_req_len >= EP0_SIZE) ? EP0_SIZE : usb_req_len;
                        memcpy(ep0_buf, usb_descr_ptr, len);
                        usb_req_len   -= len;
                        usb_descr_ptr += len;
                        USBHSD->UEP0_TX_LEN   = len;
                        USBHSD->UEP0_TX_CTRL ^= USBHS_UEP_T_TOG_DATA1;
                        USBHSD->UEP0_TX_CTRL  = (USBHSD->UEP0_TX_CTRL & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_ACK;
                        if (usb_req_len == 0) {
                            USBHSD->UEP0_RX_CTRL = USBHS_UEP_R_TOG_DATA1 | USBHS_UEP_R_RES_ACK;
                        }
                    } else if (usb_req_code == USB_SET_ADDRESS) {
                        USBHSD->DEV_AD       = usb_dev_addr;
                        USBHSD->UEP0_TX_CTRL = USBHS_UEP_T_RES_NAK;
                    } else {
                        USBHSD->UEP0_TX_LEN  = 0;
                        USBHSD->UEP0_TX_CTRL = USBHS_UEP_T_RES_NAK;
                    }
                } else {
                    USBHSD->UEP0_TX_LEN  = 0;
                    USBHSD->UEP0_TX_CTRL = (USBHSD->UEP0_TX_CTRL & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_NAK;
                }
            } else if (ep == 2) {
                USBHSD->UEP2_TX_CTRL ^= USBHS_UEP_T_TOG_DATA1;
                if (ep2_stage_ready) {
                    // Zero-gap ping-pong handoff: staged buffer is already filled, kick DMA immediately!
                    uint8_t next_sel     = ep2_dma_sel ^ 1U;
                    ep2_dma_sel          = next_sel;
                    USBHSD->UEP2_TX_DMA  = (uint32_t)ep2_tx_buf[next_sel];
                    USBHSD->UEP2_TX_LEN  = ep2_stage_len;
                    ep2_stage_ready      = 0;
                    USBHSD->UEP2_TX_CTRL = (USBHSD->UEP2_TX_CTRL & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_ACK;
                    g_last_usb_tx_tick   = ticks_now();
                } else {
                    USBHSD->UEP2_TX_CTRL = (USBHSD->UEP2_TX_CTRL & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_NAK;
                    ep2_tx_busy = 0;
                }
            } else if (ep == 3) {
                USBHSD->UEP3_TX_CTRL  = (USBHSD->UEP3_TX_CTRL & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_NAK;
                USBHSD->UEP3_TX_CTRL ^= USBHS_UEP_T_TOG_DATA1;
            }
        } else if (tok == USBHS_UIS_TOKEN_OUT) {
            if (ep == 0) {
                if (intst & USBHS_UIS_TOG_OK) {
                    if ((usb_req_type & USB_REQ_TYP_MASK) != USB_REQ_TYP_STANDARD && usb_req_code == 0x20) {
                        memcpy(line_coding, ep0_buf, 7);
                        usb_req_len = 0;
                    }
                    if (usb_req_len == 0) {
                        USBHSD->UEP0_TX_LEN  = 0;
                        USBHSD->UEP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_ACK;
                    }
                }
            } else if (ep == 2) {
                if (intst & USBHS_UIS_TOG_OK) {
                    uint16_t rxlen = USBHSD->RX_LEN;
                    if (rxlen > EP2_HS_SIZE) rxlen = EP2_HS_SIZE;
                    if (rxlen > 0) {
                        memcpy(host_cmd_buf, ep2_rx_buf, rxlen);
                        host_rx_len    = rxlen;
                        host_rx_ready  = 1;
                        g_usb_io_pulse = 1;
                    }
                    USBHSD->UEP2_RX_CTRL ^= USBHS_UEP_R_TOG_DATA1;
                    // Hold NAK until main loop consumes host_cmd_buf so rapid chunks never overwrite
                    USBHSD->UEP2_RX_CTRL = (USBHSD->UEP2_RX_CTRL & ~USBHS_UEP_R_RES_MASK) |
                                           (host_rx_ready ? USBHS_UEP_R_RES_NAK : USBHS_UEP_R_RES_ACK);
                }
            }
        }
        USBHSD->INT_FG = USBHS_UIF_TRANSFER;
    } else if (intflag & USBHS_UIF_SETUP_ACT) {
        USBHSD->UEP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_NAK;
        USBHSD->UEP0_RX_CTRL = USBHS_UEP_R_TOG_DATA1 | USBHS_UEP_R_RES_NAK;

        PUSB_SETUP_REQ s = (PUSB_SETUP_REQ)ep0_buf;
        usb_req_type = s->bRequestType;
        usb_req_code = s->bRequest;
        usb_req_val  = s->wValue;
        usb_req_len  = s->wLength;

        uint16_t len = 0;
        uint8_t err  = 0;

        if ((usb_req_type & USB_REQ_TYP_MASK) != USB_REQ_TYP_STANDARD) {
            if (usb_req_type & USB_REQ_TYP_CLASS) {
                switch (usb_req_code) {
                    case 0x21: usb_descr_ptr = line_coding; len = 7; break;
                    case 0x20:
                    case 0x22:
                    case 0x23: len = 0; break;
                    default:   err = 0xFF; break;
                }
            } else {
                err = 0xFF;
            }
            if (!err && len > 0) {
                if (usb_req_len > len) usb_req_len = len;
                len = (usb_req_len >= EP0_SIZE) ? EP0_SIZE : usb_req_len;
                memcpy(ep0_buf, usb_descr_ptr, len);
                usb_descr_ptr += len;
            }
        } else {
            switch (usb_req_code) {
                case USB_GET_DESCRIPTOR:
                    switch ((uint8_t)(usb_req_val >> 8)) {
                        case USB_DESCR_TYP_DEVICE:
                            usb_descr_ptr = dev_descr;
                            len = sizeof(dev_descr);
                            break;
                        case USB_DESCR_TYP_CONFIG:
                            usb_speed = ((USBHSD->SPEED_TYPE & 0x03) == 0x01) ? 1 : 0;
                            usb_descr_ptr = usb_speed ? cfg_descr_hs : cfg_descr_fs;
                            len = usb_speed ? sizeof(cfg_descr_hs) : sizeof(cfg_descr_fs);
                            break;
                        case USB_DESCR_TYP_STRING:
                            switch ((uint8_t)(usb_req_val & 0xFF)) {
                                case 0: usb_descr_ptr = str_lang; len = sizeof(str_lang); break;
                                case 1: usb_descr_ptr = str_mfg;  len = sizeof(str_mfg);  break;
                                case 2: usb_descr_ptr = str_prod; len = sizeof(str_prod); break;
                                case 3: usb_descr_ptr = str_ser;  len = sizeof(str_ser);  break;
                                default: err = 0xFF; break;
                            }
                            break;
                        case USB_DESCR_TYP_QUALIF:
                            usb_descr_ptr = qual_descr;
                            len = sizeof(qual_descr);
                            break;
                        case USB_DESCR_TYP_SPEED: {
                            const uint8_t *src = usb_speed ? cfg_descr_fs : cfg_descr_hs;
                            len = sizeof(cfg_descr_hs);
                            memcpy(osc_descr, src, len);
                            osc_descr[1] = 0x07;
                            usb_descr_ptr = osc_descr;
                            break;
                        }
                        default: err = 0xFF; break;
                    }
                    if (!err) {
                        if (usb_req_len > len) usb_req_len = len;
                        len = (usb_req_len >= EP0_SIZE) ? EP0_SIZE : usb_req_len;
                        memcpy(ep0_buf, usb_descr_ptr, len);
                        usb_descr_ptr += len;
                    }
                    break;
                case USB_SET_ADDRESS:
                    usb_dev_addr = (uint8_t)(usb_req_val & 0xFF);
                    break;
                case USB_GET_CONFIGURATION:
                    ep0_buf[0] = usb_dev_cfg;
                    if (usb_req_len > 1) usb_req_len = 1;
                    len = 1;
                    break;
                case USB_SET_CONFIGURATION:
                    usb_dev_cfg = (uint8_t)(usb_req_val & 0xFF);
                    usb_enum_ok = (usb_dev_cfg != 0) ? 1 : 0;
                    break;
                case USB_GET_INTERFACE:
                    ep0_buf[0] = 0;
                    if (usb_req_len > 1) usb_req_len = 1;
                    len = 1;
                    break;
                case USB_SET_INTERFACE:
                case USB_CLEAR_FEATURE:
                case USB_SET_FEATURE:
                    break;
                case USB_GET_STATUS:
                    ep0_buf[0] = 0;
                    ep0_buf[1] = 0;
                    if (usb_req_len > 2) usb_req_len = 2;
                    len = usb_req_len;
                    break;
                default: err = 0xFF; break;
            }
        }

        if (err == 0xFF) {
            USBHSD->UEP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_STALL;
            USBHSD->UEP0_RX_CTRL = USBHS_UEP_R_TOG_DATA1 | USBHS_UEP_R_RES_STALL;
        } else {
            if (usb_req_type & 0x80) {
                uint16_t send_len = (usb_req_len > EP0_SIZE) ? EP0_SIZE : len;
                usb_req_len -= send_len;
                USBHSD->UEP0_TX_LEN  = send_len;
                USBHSD->UEP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_ACK;
                if (usb_req_len == 0) {
                    USBHSD->UEP0_RX_CTRL = USBHS_UEP_R_TOG_DATA1 | USBHS_UEP_R_RES_ACK;
                }
            } else {
                if (usb_req_len == 0) {
                    USBHSD->UEP0_TX_LEN  = 0;
                    USBHSD->UEP0_TX_CTRL = USBHS_UEP_T_TOG_DATA1 | USBHS_UEP_T_RES_ACK;
                } else {
                    USBHSD->UEP0_RX_CTRL = USBHS_UEP_R_TOG_DATA1 | USBHS_UEP_R_RES_ACK;
                }
            }
        }
        USBHSD->INT_FG = USBHS_UIF_SETUP_ACT;
    } else if (intflag & USBHS_UIF_BUS_RST) {
        usb_dev_cfg  = 0;
        usb_dev_addr = 0;
        usb_enum_ok  = 0;
        USBHSD->DEV_AD = 0;
        usbhs_endpoints_reset();
        USBHSD->INT_FG = USBHS_UIF_BUS_RST;
    } else {
        USBHSD->INT_FG = intflag;
    }
}

static inline void usbhs_rearm_ep2_rx(void) {
    host_rx_ready = 0;
    USBHSD->UEP2_RX_CTRL = (USBHSD->UEP2_RX_CTRL & ~USBHS_UEP_R_RES_MASK) | USBHS_UEP_R_RES_ACK;
}

static void ep2_kick_dma(const uint8_t *src, uint16_t len) {
    uint8_t next_sel = ep2_dma_sel ^ 1U;
    uint8_t *dst = ep2_tx_buf[next_sel];
    memcpy(dst, src, len);
    ep2_dma_sel          = next_sel;
    USBHSD->UEP2_TX_DMA  = (uint32_t)dst;
    USBHSD->UEP2_TX_LEN  = len;
    ep2_tx_busy          = 1;
    ep2_stage_ready      = 0;
    USBHSD->UEP2_TX_CTRL = (USBHSD->UEP2_TX_CTRL & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_ACK;
    g_last_usb_tx_tick   = ticks_now();
    g_usb_io_pulse       = 1;
}

static void cdc_write_ascii(const char *buf, size_t len) {
    if (!usb_enum_ok || len == 0) return;
    uint16_t maxp = usb_speed ? EP2_HS_SIZE : EP2_FS_SIZE;
    while (len > 0) {
        uint32_t t0 = ticks_now();
        while (ep2_tx_busy) {
            usbhs_poll();
            if ((uint32_t)(ticks_now() - t0) > (g_sysclk_hz / 20)) return;
        }
        uint16_t chunk = (len > maxp) ? maxp : (uint16_t)len;
        ep2_kick_dma((const uint8_t *)buf, chunk);
        buf += chunk;
        len -= chunk;
    }
}

// ============================================================================
// High-Speed Binary Packet Streamer & Host Control Multiplexer (8 KiB TX Ring)
// ============================================================================
#define TX_RING_SIZE 8192U
#define TX_RING_MASK (TX_RING_SIZE - 1U)

static __attribute__((aligned(4))) uint8_t g_tx_ring[TX_RING_SIZE];
static uint16_t g_tx_head = 0;
static uint16_t g_tx_tail = 0;

static uint8_t  g_binary_mode       = 0;
static uint8_t  g_stream_isoch_en   = 0;
static uint16_t g_fifo_frame_rem    = 0;
static uint16_t g_fifo_avail_cached = 0;
static uint8_t  g_ctrl_reply[192];
static uint16_t g_ctrl_reply_len    = 0;
static uint8_t  g_ctrl_flush_now    = 0;

static inline uint16_t tx_ring_used(void) {
    return (uint16_t)((g_tx_head - g_tx_tail) & TX_RING_MASK);
}

static inline uint16_t tx_ring_free(void) {
    return (uint16_t)((TX_RING_SIZE - 1U) - tx_ring_used());
}

static void tx_ring_push(const uint8_t *src, uint16_t len) {
    uint16_t first = (uint16_t)(TX_RING_SIZE - g_tx_head);
    if (first > len) first = len;
    memcpy(&g_tx_ring[g_tx_head], src, first);
    if (len > first) {
        memcpy(&g_tx_ring[0], src + first, (size_t)(len - first));
    }
    g_tx_head = (uint16_t)((g_tx_head + len) & TX_RING_MASK);
}

static void tx_ring_stage_or_kick_usb(uint16_t len) {
    uint8_t target_sel = ep2_dma_sel ^ 1U;
    uint8_t *dst = ep2_tx_buf[target_sel];
    uint16_t first = (uint16_t)(TX_RING_SIZE - g_tx_tail);
    if (first > len) first = len;
    memcpy(dst, &g_tx_ring[g_tx_tail], first);
    if (len > first) {
        memcpy(dst + first, &g_tx_ring[0], (size_t)(len - first));
    }
    g_tx_tail = (uint16_t)((g_tx_tail + len) & TX_RING_MASK);

    usbhs_poll();
    if (!ep2_tx_busy) {
        ep2_dma_sel          = target_sel;
        USBHSD->UEP2_TX_DMA  = (uint32_t)dst;
        USBHSD->UEP2_TX_LEN  = len;
        ep2_tx_busy          = 1;
        ep2_stage_ready      = 0;
        USBHSD->UEP2_TX_CTRL = (USBHSD->UEP2_TX_CTRL & ~USBHS_UEP_T_RES_MASK) | USBHS_UEP_T_RES_ACK;
        g_last_usb_tx_tick   = ticks_now();
    } else {
        ep2_stage_len   = len;
        ep2_stage_ready = 1;
    }
}

static void service_usb_tx_from_ring(void) {
    usbhs_poll();
    if (!usb_enum_ok) return;
    if (ep2_tx_busy && ep2_stage_ready) return;

    uint16_t used = tx_ring_used();
    if (used == 0) return;
    uint16_t maxp = usb_speed ? EP2_HS_SIZE : EP2_FS_SIZE;

    if (used >= maxp) {
        uint16_t send_n = maxp;
        if (g_ctrl_flush_now && used == maxp) {
            send_n = (uint16_t)(maxp - 1U);
        }
        tx_ring_stage_or_kick_usb(send_n);
            } else if (!ep2_tx_busy) {
                uint32_t idle_ticks = (uint32_t)(ticks_now() - g_last_usb_tx_tick);
                if (g_ctrl_flush_now || idle_ticks >= (g_sysclk_hz / 4000UL)) {
                    tx_ring_stage_or_kick_usb(used);
                    if (g_tx_head == g_tx_tail) {
                        g_tx_head = g_tx_tail = 0; // Re-align ring to 4-byte boundary whenever drained idle!
                    }
                    g_ctrl_flush_now = 0;
                }
            }
}

static void queue_ctrl_reply(uint8_t opcode, uint8_t seq, const uint8_t *payload, uint16_t plen) {
    if ((uint16_t)(plen + 6U) > sizeof(g_ctrl_reply)) plen = (uint16_t)(sizeof(g_ctrl_reply) - 6U);
    uint16_t body_len = (uint16_t)(2U + plen);
    g_ctrl_reply[0] = 0xBBU;
    g_ctrl_reply[1] = 0xAAU;
    g_ctrl_reply[2] = (uint8_t)(body_len & 0xFFU);
    g_ctrl_reply[3] = (uint8_t)(body_len >> 8);
    g_ctrl_reply[4] = opcode;
    g_ctrl_reply[5] = seq;
    if (plen > 0) memcpy(&g_ctrl_reply[6], payload, plen);
    g_ctrl_reply_len = (uint16_t)(4U + body_len);
    g_ctrl_flush_now = 1;
}

static int      g_cdone_ok       = 0;
static uint8_t  g_fsmc_magic     = 0;
static uint8_t  g_fsmc_status    = 0;
static uint32_t g_cyc_delta      = 0;
static uint8_t  g_phy_regs[8];
static uint8_t  g_phy_ok_mask    = 0;
static uint32_t g_rx_total_bytes = 0;
static uint32_t g_rx_pkts        = 0;

static void pump_binary_stream(void) {
    // 1. At packet boundary, inject any pending control reply first
    if (g_fifo_frame_rem == 0 && g_ctrl_reply_len > 0) {
        if (tx_ring_free() >= g_ctrl_reply_len) {
            tx_ring_push(g_ctrl_reply, g_ctrl_reply_len);
            g_ctrl_reply_len = 0;
        }
    }
    service_usb_tx_from_ring();

    // 2. Drain hardware-framed [0xBB, 0x55, len_lo, len_hi, pkt...] records from 64 KiB FPGA SPRAM FIFO
    if (g_cdone_ok && (g_stream_isoch_en || g_fifo_frame_rem > 0)) {
        for (int iter = 0; iter < 12; ++iter) {
            service_usb_tx_from_ring();
            if (g_fifo_frame_rem == 0) {
                if (!g_stream_isoch_en) break;
                if (g_ctrl_reply_len > 0) break;
                if (tx_ring_free() < 640U) break;
                if (g_fifo_avail_cached < 4U) {
                    if (!gpio_get_fpga_irq()) break;
                    g_fifo_avail_cached = fpga_rx_fifo_count();
                    if (g_fifo_avail_cached < 4U) break;
                }

                uint8_t hdr[4];
                fpga_fifo_read_burst(hdr, 4);
                g_fifo_avail_cached = (uint16_t)(g_fifo_avail_cached - 4U);
                uint16_t plen = (uint16_t)hdr[2] | ((uint16_t)hdr[3] << 8);
                if (hdr[0] != 0xBBU || hdr[1] != 0x55U || plen == 0 || plen > 2048U) {
                    fpga_csr_cmd(0xE7U); // Re-sync SPRAM FIFO on framing error
                    g_fifo_frame_rem    = 0;
                    g_fifo_avail_cached = 0;
                    break;
                }
                tx_ring_push(hdr, 4);
                // SPRAM commits full packets atomically, so all wire_len bytes are already readable!
                g_fifo_frame_rem = (uint16_t)((plen + 1U) & ~1U);
                if (g_fifo_avail_cached < g_fifo_frame_rem) {
                    g_fifo_avail_cached = g_fifo_frame_rem;
                }
                g_rx_total_bytes += 4U;
                g_rx_pkts++;
            }

            if (g_fifo_frame_rem > 0) {
                uint16_t space = tx_ring_free();
                if (space == 0) break;
                uint16_t n = g_fifo_frame_rem;
                if (n > space) n = space;
                if (n > 512U)  n = 512U; // Ping-pong EP2 DMA buffers 2x512B in hardware while reading 512B!

                uint16_t first = (uint16_t)(TX_RING_SIZE - g_tx_head);
                if (first > n) first = n;
                fpga_fifo_read_burst(&g_tx_ring[g_tx_head], first);
                if (n > first) {
                    fpga_fifo_read_burst(&g_tx_ring[0], (size_t)(n - first));
                }
                g_tx_head           = (uint16_t)((g_tx_head + n) & TX_RING_MASK);
                g_fifo_frame_rem    = (uint16_t)(g_fifo_frame_rem - n);
                g_fifo_avail_cached = (g_fifo_avail_cached >= n) ? (uint16_t)(g_fifo_avail_cached - n) : 0U;
                g_rx_total_bytes   += n;
                service_usb_tx_from_ring();
            }
        }
    }

    service_usb_tx_from_ring();
}

static void handle_binary_command(const uint8_t *cmd, uint16_t rxlen) {
    if (rxlen < 4) return;
    uint8_t opcode = cmd[1];
    uint8_t seq    = cmd[2];
    uint8_t alen   = cmd[3];
    const uint8_t *args = &cmd[4];
    if ((uint16_t)(4U + alen) > rxlen && opcode != 0xB1U) {
        alen = (uint8_t)(rxlen - 4U);
    }

    g_binary_mode = 1;

    switch (opcode) {
        case 0x01U: { // CMD_GET_STATUS (54 bytes payload)
            uint8_t p[54];
            memset(p, 0, sizeof(p));
            p[0] = g_cdone_ok ? fpga_csr_read(BB_CSR_MAGIC) : 0x00U;
            p[1] = g_cdone_ok ? fpga_csr_read(BB_CSR_STATUS) : 0x00U;
            p[2] = g_cdone_ok ? fpga_csr_read(0x3CU) : 0x00U;
            p[3] = (uint8_t)(g_local_node_id & 0xFFU);
            p[4] = (uint8_t)(g_local_node_id >> 8);
            p[5] = g_is_root;
            uint16_t fifo_cnt = g_cdone_ok ? fpga_rx_fifo_count() : 0;
            p[6] = (uint8_t)(fifo_cnt & 0xFFU);
            p[7] = (uint8_t)(fifo_cnt >> 8);
            uint16_t cm_cnt = g_cdone_ok
                ? (uint16_t)((uint16_t)fpga_csr_read(0x3EU) | ((uint16_t)fpga_csr_read(0x3FU) << 8))
                : 0;
            p[8]  = (uint8_t)(cm_cnt & 0xFFU);
            p[9]  = (uint8_t)(cm_cnt >> 8);

            uint32_t ct    = g_cdone_ok ? fpga_read_cycle_time() : 0;
            uint32_t hwb   = g_cdone_ok ? fpga_read_u32_csr(0x0CU) : 0;
            uint32_t hwp   = g_cdone_ok ? fpga_read_u32_csr(0x34U) : 0;
            uint32_t hwcrc = g_cdone_ok ? fpga_read_u32_csr(0x38U) : 0;
            wr_be32(&p[10], ct);
            wr_be32(&p[14], hwb);
            wr_be32(&p[18], hwp);
            wr_be32(&p[22], hwcrc);
            wr_be32(&p[26], g_irm_bw);
            wr_be32(&p[30], g_irm_ch_hi);
            wr_be32(&p[34], g_irm_ch_lo);
            wr_be32(&p[38], g_async_req_served);
            wr_be32(&p[42], g_rx_total_bytes);

            uint8_t ok_mask = 0;
            if (g_cdone_ok) {
                for (uint8_t r = 0; r < 7; ++r) {
                    uint8_t rv = 0xFFU;
                    if (fpga_phy_reg_read(r, &rv) == 0) {
                        p[46 + r] = rv;
                        ok_mask |= (uint8_t)(1U << r);
                    }
                }
            }
            p[53] = ok_mask;
            queue_ctrl_reply(opcode, seq, p, sizeof(p));
            break;
        }

        case 0x02U: { // CMD_SET_MODE: args[0] = flags
            uint8_t flags = (alen >= 1) ? args[0] : 0;
            if (flags & 0x10U) { // Trigger 1394 Bus Reset as Root + Contender
                standalone_1394_init();
            }
            if (flags & 0x02U) fpga_csr_cmd(0xE3U); // hdv_filter_en=1 + fifo_clr
            else if (flags & 0x08U) fpga_csr_cmd(0xE2U); // raw mode + fifo_clr

            if (flags & 0x04U) { // Clear counters & FIFO
                fpga_csr_cmd(0x30U);
                fpga_csr_cmd(0xE7U);
                g_fifo_frame_rem    = 0;
                g_fifo_avail_cached = 0;
                g_tx_head = g_tx_tail = 0;
                g_rx_total_bytes = 0;
                g_rx_pkts = 0;
            }
            g_stream_isoch_en = (flags & 0x01U) ? 1U : 0U;
            if ((flags & 0x20U) != 0) {
                g_binary_mode     = 0;
                g_stream_isoch_en = 0;
            }
            uint8_t rep[2] = {
                fpga_csr_read(BB_CSR_STATUS),
                fpga_csr_read(0x3CU)
            };
            queue_ctrl_reply(opcode, seq, rep, 2);
            break;
        }

        case 0x03U: { // CMD_ASYNC_TX: args[0]=speed, args[1]=clear_flags, args[2..]=wire packet
            uint8_t rc = 0xFFU;
            if (alen >= 18) {
                uint8_t spd  = args[0];
                uint8_t cflg = args[1];
                if (cflg & 0x01U) g_async_resp_len = 0;
                if (cflg & 0x02U) g_fcp_resp_len   = 0;
                int r = fpga_async_tx_packet(&args[2], (uint8_t)(alen - 2U), spd);
                rc = (r == 0) ? 0x00U : (uint8_t)(0x80U | (uint8_t)(-r));
            }
            queue_ctrl_reply(opcode, seq, &rc, 1);
            break;
        }

        case 0x04U: { // CMD_POLL_ASYNC_RESP: returns latest Async Resp + latest FCP Resp
            uint8_t out[120];
            out[0] = g_async_resp_seq;
            out[1] = g_async_resp_len;
            uint8_t al = (g_async_resp_len > 64U) ? 64U : g_async_resp_len;
            if (al > 0) memcpy(&out[2], g_async_resp, al);
            uint16_t pos = (uint16_t)(2U + al);
            out[pos + 0] = g_fcp_resp_seq;
            out[pos + 1] = g_fcp_resp_len;
            uint8_t fl = (g_fcp_resp_len > 48U) ? 48U : g_fcp_resp_len;
            if (fl > 0) memcpy(&out[pos + 2U], g_fcp_resp, fl);
            queue_ctrl_reply(opcode, seq, out, (uint16_t)(pos + 2U + fl));
            break;
        }

        case 0x05U: { // CMD_PHY_REG_RW: args[0]=is_wr, args[1]=reg, args[2]=val
            uint8_t rep[2] = {0xFFU, 0x00U};
            if (alen >= 2) {
                uint8_t is_wr = args[0];
                uint8_t reg   = args[1] & 0x0FU;
                if (is_wr && alen >= 3) {
                    fpga_phy_reg_write(reg, args[2]);
                }
                uint8_t rv = 0xFFU;
                if (fpga_phy_reg_read(reg, &rv) == 0) {
                    rep[0] = 0x00U;
                    rep[1] = rv;
                }
            }
            queue_ctrl_reply(opcode, seq, rep, 2);
            break;
        }

        case 0xB0U: { // CMD_FPGA_RELOAD_BEGIN (live SPI2 RAM bitstream reload over USB!)
            g_stream_isoch_en = 0;
            g_fifo_frame_rem  = 0;
            g_cdone_ok        = 0;
            fsmc_pins_float_for_fpga_reload();
            gpio_set_creset_b(0);
            gpio_set_spi_ss_b(0);
            delay_us(5);
            gpio_set_creset_b(1);
            delay_us(1300);
            uint8_t ok = 0;
            queue_ctrl_reply(opcode, seq, &ok, 1);
            break;
        }

        case 0xB1U: { // CMD_FPGA_RELOAD_CHUNK: [0xA5, 0xB1, seq, len_lo, len_hi, data...]
            if (rxlen >= 5) {
                uint16_t clen = (uint16_t)cmd[3] | ((uint16_t)cmd[4] << 8);
                if ((uint16_t)(5U + clen) > rxlen) clen = (uint16_t)(rxlen - 5U);
                if (clen > 0) spi2_write_bytes(&cmd[5], clen);
            }
            uint8_t ok = 0;
            queue_ctrl_reply(opcode, seq, &ok, 1);
            break;
        }

        case 0xB2U: { // CMD_FPGA_RELOAD_END
            gpio_set_spi_ss_b(1);
            static const uint8_t dummy[16] = {0};
            spi2_write_bytes(dummy, sizeof(dummy));
            g_cdone_ok = gpio_get_cdone() ? 1 : 0;
            if (g_cdone_ok) {
                fsmc_pins_enable_after_fpga_boot();
                fsmc_fpga_init();
                delay_ms(5);
                standalone_1394_init();
            }
            uint8_t rep[2] = {(uint8_t)g_cdone_ok, g_cdone_ok ? fpga_csr_read(BB_CSR_MAGIC) : 0x00U};
            queue_ctrl_reply(opcode, seq, rep, 2);
            break;
        }

        default:
            break;
    }
}

// ============================================================================
// Lightweight Human-Readable Diagnostics (when g_binary_mode == 0)
// ============================================================================
static char fmt_buf[1024];
static size_t fmt_pos = 0;
static void fb_reset(void) { fmt_pos = 0; }
static void fb_putc(char c) { if (fmt_pos < sizeof(fmt_buf)) fmt_buf[fmt_pos++] = c; }
static void fb_puts(const char *s) { while (*s) fb_putc(*s++); }
static void fb_hex(uint32_t v, int digits) {
    static const char hx[] = "0123456789ABCDEF";
    for (int i = (digits - 1) * 4; i >= 0; i -= 4) fb_putc(hx[(v >> i) & 0xF]);
}
static void fb_u32(uint32_t v) {
    char tmp[12];
    int n = 0;
    if (v == 0) { fb_putc('0'); return; }
    while (v > 0) { tmp[n++] = (char)('0' + (v % 10)); v /= 10; }
    while (n--) fb_putc(tmp[n]);
}
static void fb_flush(void) { cdc_write_ascii(fmt_buf, fmt_pos); fmt_pos = 0; }

static void run_fpga_phy_selftest(void) {
    if (!g_cdone_ok) return;
    g_fsmc_magic  = fpga_csr_read(BB_CSR_MAGIC);
    g_fsmc_status = fpga_csr_read(BB_CSR_STATUS);

    uint32_t c0 = fpga_read_cycle_time();
    delay_ms(10);
    uint32_t c1 = fpga_read_cycle_time();
    uint32_t t0_ticks = ((c0 >> 12) & 0x1FFFU) * 3072U + (c0 & 0xFFFU);
    uint32_t t1_ticks = ((c1 >> 12) & 0x1FFFU) * 3072U + (c1 & 0xFFFU);
    if (t1_ticks >= t0_ticks) g_cyc_delta = t1_ticks - t0_ticks;
    else                      g_cyc_delta = (8000U * 3072U - t0_ticks) + t1_ticks;

    g_phy_ok_mask = 0;
    for (uint8_t r = 0; r < 8; ++r) {
        uint8_t v = 0xFF;
        if (fpga_phy_reg_read(r, &v) == 0) {
            g_phy_regs[r] = v;
            g_phy_ok_mask |= (uint8_t)(1U << r);
        } else {
            g_phy_regs[r] = 0xFF;
        }
    }
}

static int g_hexdump_en = 1;

static void print_bringup_report(void) {
    run_fpga_phy_selftest();
    uint32_t hw_bytes  = fpga_read_u32_csr(0x0C);
    uint32_t hw_pkts   = fpga_read_u32_csr(0x34);
    uint32_t hw_crc_ok = fpga_read_u32_csr(0x38);
    uint8_t  ctrl      = fpga_csr_read(0x3C);
    uint16_t cm_cnt    = (uint16_t)fpga_csr_read(0x3E) | ((uint16_t)fpga_csr_read(0x3F) << 8);
    static const char *spd_names[4] = {"S100", "S200", "S400", "S400"};

    fb_reset();
    fb_puts("\r\n=== BurningBridge Standalone IEEE 1394a Cycle Master + HDV Report ===\r\n");
    fb_puts("1. MCU Clock (Y3 8MHz -> 96MHz PLL): ");
    fb_puts(g_hse_ok ? "PASS (HSE 8.000 MHz)" : "WARN (HSI)");
    fb_puts(" | USB: ");
    fb_puts(usb_speed ? "480 Mbps High-Speed\r\n" : "12 Mbps Full-Speed\r\n");

    fb_puts("2. FPGA (iCE40UP5K) & FSMC Magic:    ");
    fb_puts(g_cdone_ok ? "CDONE=1, Magic=0x" : "CDONE=0, Magic=0x");
    fb_hex(g_fsmc_magic, 2);
    fb_puts(" | SYSCLK: ");
    fb_u32(g_cyc_delta);
    fb_puts(" ticks/10ms\r\n");

    fb_puts("3. Standalone 1394 Node & CycleMstr: Node=0x");
    fb_hex(g_local_node_id, 4);
    fb_puts(" Root=");
    fb_u32(g_is_root);
    fb_puts(" CM_EN=");
    fb_u32((ctrl >> 7) & 1);
    fb_puts(" HDV_FLT=");
    fb_u32((ctrl >> 6) & 1);
    fb_puts(" AUTO_ACK=");
    fb_u32((ctrl >> 5) & 1);
    fb_puts(" CM_Sent=");
    fb_u32(cm_cnt);
    fb_puts("\r\n");

    fb_puts("4. IRM Resources & Async Responder:  BW=");
    fb_u32(g_irm_bw);
    fb_puts(" CH_LO=0x");
    fb_hex(g_irm_ch_lo, 8);
    fb_puts(" AsyncServed=");
    fb_u32(g_async_req_served);
    fb_puts(" LastSpd=");
    fb_puts(spd_names[g_fsmc_status & 3]);
    fb_puts("\r\n");

    fb_puts("5. TSB41AB2 PHY Regs (0..7):        ");
    for (int r = 0; r < 8; ++r) {
        fb_puts(" R");
        fb_u32((uint32_t)r);
        fb_puts("=");
        if (g_phy_ok_mask & (1U << r)) {
            fb_puts("0x");
            fb_hex(g_phy_regs[r], 2);
        } else {
            fb_puts("ERR ");
        }
    }
    fb_puts("\r\n6. Wire-Speed HW Counters:           Bytes=");
    fb_u32(hw_bytes);
    fb_puts(" Pkts=");
    fb_u32(hw_pkts);
    fb_puts(" CRC32_OK=");
    fb_u32(hw_crc_ok);
    fb_puts(" Streamed=");
    fb_u32(g_rx_total_bytes);
    fb_puts(" (");
    fb_u32(g_rx_pkts);
    fb_puts(" pkts, rst=");
    fb_u32(g_bus_reset_cnt);
    fb_puts(")\r\n");
    fb_flush();
}

int main(void) {
    clock_init_96mhz();
    board_periph_pins_init();
    gpio_set_mcu_stat(1);

    if (ice40_load_bitstream(fpga_bitstream, sizeof(fpga_bitstream)) == 0) {
        g_cdone_ok = 1;
        fsmc_pins_enable_after_fpga_boot();
        fsmc_fpga_init();
        delay_ms(5);
        standalone_1394_init();
        run_fpga_phy_selftest();
    }

    usbhs_cdc_init();
    uart1_puts("[BB] BurningBridge standalone 1394a Cycle Master booted\r\n");

    int all_pass = g_hse_ok && g_cdone_ok && (g_fsmc_magic == 0x42) &&
                   (g_cyc_delta > 235000 && g_cyc_delta < 256000) &&
                   ((g_phy_ok_mask & 0x01) != 0);

    uint32_t last_blink      = ticks_now();
    uint32_t last_pwr_poll   = ticks_now();
    uint32_t usb_led_start   = 0;
    uint8_t  usb_led_active  = 0;
    uint32_t pwr_blink_tick  = ticks_now();
    int      pwr_led_state   = 0;
    uint32_t flash_hold_t0   = 0;
    uint8_t  flash_holding   = 0;
    uint32_t last_report     = ticks_now();
    uint32_t last_async_poll = ticks_now();
    int      led_state       = 0;
    uint8_t  pkt_chunk[64];
    gpio_set_mcu_stat(0);

    for (;;) {
        usbhs_poll();

        if (g_cdone_ok) {
            uint32_t tp = ticks_now();
            if (!g_stream_isoch_en || (uint32_t)(tp - last_async_poll) >= (g_sysclk_hz / 500UL)) {
                last_async_poll = tp;
                poll_1394_bus_and_async();
            }
        }

        if (host_rx_ready) {
            uint16_t rxlen = host_rx_len;
            if (host_cmd_buf[0] == 0xA5U) {
                handle_binary_command(host_cmd_buf, rxlen);
                usbhs_rearm_ep2_rx();
            } else {
                uint8_t cmd = host_cmd_buf[0];
                usbhs_rearm_ep2_rx();
                g_binary_mode     = 0;
                g_stream_isoch_en = 0;
                if (cmd == 'c') {
                    fpga_csr_cmd(0x30U);
                    fpga_csr_cmd(0xE7U);
                    g_rx_total_bytes = 0;
                    g_rx_pkts = 0;
                } else if (cmd == 's') {
                    g_hexdump_en = !g_hexdump_en;
                } else if (cmd == 'l') {
                    standalone_1394_init();
                }
                last_report = ticks_now();
                print_bringup_report();
            }
        }

        if (g_binary_mode) {
            pump_binary_stream();
        } else if (usb_enum_ok) {
            uint32_t now = ticks_now();
            if (g_cdone_ok && g_hexdump_en &&
                (uint32_t)(now - last_report) >= (g_sysclk_hz * 2UL)) {
                last_report = now;
                if ((fpga_csr_read(BB_CSR_STATUS) & 0x20U) != 0) {
                    uint16_t avail = fpga_rx_fifo_count();
                    uint16_t n = (avail > sizeof(pkt_chunk)) ? sizeof(pkt_chunk) : avail;
                    if (n > 0) {
                        fpga_fifo_read_burst(pkt_chunk, n);
                        g_rx_total_bytes += n;
                        g_rx_pkts++;
                        fb_reset();
                        fb_puts("[HDV-FIFO ");
                        fb_u32(n);
                        fb_puts("B] ");
                        uint16_t show = (n > 28) ? 28 : n;
                        for (uint16_t i = 0; i < show; ++i) {
                            fb_hex(pkt_chunk[i], 2);
                            fb_putc(' ');
                        }
                        if (n > show) fb_puts("...");
                        fb_puts("\r\n");
                        fb_flush();
                    }
                }
                print_bringup_report();
            }
        }

        uint32_t now = ticks_now();

        // 1. D7 (PA3 DATA I/O): blink ~12.5 Hz (40 ms ON / 40 ms OFF) on USB 2.0 HS data I/O, or fast-blink on self-test fault
        if (!all_pass) {
            if ((uint32_t)(now - last_blink) >= (g_sysclk_hz / 20UL)) {
                last_blink = now;
                led_state = !led_state;
                gpio_set_mcu_stat(led_state);
            }
        } else {
            uint32_t half_win = g_sysclk_hz / 25UL; // 40 ms
            if (!usb_led_active && g_usb_io_pulse) {
                g_usb_io_pulse = 0;
                usb_led_active = 1;
                usb_led_start  = now;
                gpio_set_mcu_stat(1);
            } else if (usb_led_active) {
                uint32_t dt = (uint32_t)(now - usb_led_start);
                if (dt >= (half_win * 2UL)) {
                    usb_led_active = 0;
                    gpio_set_mcu_stat(0);
                } else if (dt >= half_win) {
                    gpio_set_mcu_stat(0);
                }
            }
        }

        // 2. D9 (PA5 PWR IN): solid ON when POWER IN >= 8.8 V & CH224A PG ok; blink 2.5 Hz if additional power needed
        if ((uint32_t)(now - last_pwr_poll) >= (g_sysclk_hz / 20UL)) {
            last_pwr_poll = now;
            int pwr_ok = (gpio_get_pd_pg_n() == 0) && (adc1_read_vp_mv() >= 8800UL);
            if (pwr_ok) {
                pwr_led_state = 1;
                gpio_set_pwr_in_led(1);
            } else if ((uint32_t)(now - pwr_blink_tick) >= (g_sysclk_hz / 5UL)) {
                pwr_blink_tick = now;
                pwr_led_state  = !pwr_led_state;
                gpio_set_pwr_in_led(pwr_led_state);
            }
        }

        // 3. SW1 (PB2 FLASH): 50 ms debounced single-button live jump to WCH USB ISP bootloader
        if (gpio_get_flash_btn()) {
            if (!flash_holding) {
                flash_holding = 1;
                flash_hold_t0 = now;
            } else if ((uint32_t)(now - flash_hold_t0) >= (g_sysclk_hz / 20UL)) {
                jump_to_wch_usb_bootloader();
            }
        } else {
            flash_holding = 0;
        }
    }
}
