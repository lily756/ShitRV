/* ZEP-RV32 4 KB BootROM Firmware (v2 High-Performance 99 MHz 0xBB CRM XIP)
 * - Initializes BL702 UART0 (115200 8N1) on bone-stock 8 MB Tang Nano 9K
 * - Checks Force-Download pin (S2 / Pin 25) + brief sync window (CRC32 binary loader)
 * - Auto-calibrates P25Q32H Flash XIP: safe 24.75 MHz 0x3B -> 8-tap RX phase sweep ->
 *   locks dead-center phase at 99 MHz 0xBB Dual-I/O CRM (auto-fallback to 49.5 / 24.75 MHz!)
 * - Linux XIP Boot: initializes Dual Displays (with 0-BSRAM ips_dirty!), copies OpenSBI + DTB, jumps!
 */
#include <stdint.h>
#include "../include/soc_regs.h"

#define REG32(a) (*(volatile uint32_t *)(a))

/* UART0 NS16550A (reg-shift=2) */
#define UART_RBR (ZEP_UART0_BASE + 0x00)
#define UART_THR (ZEP_UART0_BASE + 0x00)
#define UART_DLL (ZEP_UART0_BASE + 0x00)
#define UART_DLM (ZEP_UART0_BASE + 0x04)
#define UART_FCR (ZEP_UART0_BASE + 0x08)
#define UART_LCR (ZEP_UART0_BASE + 0x0C)
#define UART_LSR (ZEP_UART0_BASE + 0x14)

/* SYS_CTRL */
#define SYS_ID       (ZEP_SYS_CTRL_BASE + 0x00)
#define SYS_BOOT     (ZEP_SYS_CTRL_BASE + 0x04)
#define SYS_SCRATCH0 (ZEP_SYS_CTRL_BASE + 0x0C)
#define SYS_SCRATCH1 (ZEP_SYS_CTRL_BASE + 0x10)

/* GPIO */
#define GPIO_DIR (ZEP_GPIO_BASE + 0x00)
#define GPIO_OUT (ZEP_GPIO_BASE + 0x04)

/* SPI0 Flash XIP / Command */
#define SPI0_CTRL (ZEP_SPI0_XIP_CTRL_BASE + 0x00)
#define SPI0_STAT (ZEP_SPI0_XIP_CTRL_BASE + 0x04)
#define SPI0_TX   (ZEP_SPI0_XIP_CTRL_BASE + 0x08)
#define SPI0_RX   (ZEP_SPI0_XIP_CTRL_BASE + 0x0C)

/* ST7789 1.14" IPS Controller & HDMI Scanout */
#define LCD_CTRL  (ZEP_SPI2_LCD_BASE + 0x00)
#define LCD_FB    (ZEP_SPI2_LCD_BASE + 0x04)
#define LCD_TX    (ZEP_SPI2_LCD_BASE + 0x08)
#define LCD_STAT  (ZEP_SPI2_LCD_BASE + 0x0C)
#define HDMI_CTRL (ZEP_DISP_CTRL_BASE + 0x00)
#define HDMI_FB   (ZEP_DISP_CTRL_BASE + 0x04)

/* CLINT mtime (1 MHz) */
#define CLINT_MTIME_LO (ZEP_CLINT_BASE + 0xBFF8)

/* Linux 6.6 RV32 4M-Aligned XIP Flash Layout (4 MB P25Q32U) */
#define FLASH_LINUX_XIP  0x20000000UL /* 0x2000_0000..0x203A_FFFF (3776 KB) */
#define FLASH_OPENSBI    0x203B0000UL /* 0x203B_0000..0x203F_BFFF (304 KB)  */
#define FLASH_OPENSBI_SZ 0x0004C000UL
#define FLASH_DTB        0x203FC000UL /* 0x203F_C000..0x203F_FFFF (16 KB)   */
#define FLASH_DTB_SZ     0x00004000UL

#define RAM_OPENSBI_ADDR 0x80700000UL /* 1 MB-aligned NAPOT OpenSBI FW_TEXT_START & DTS */
#define RAM_DTB_ADDR     0x80780000UL /* Matches OpenSBI FW_JUMP_FDT_ADDR    */
#define FDT_MAGIC_LE     0xEDFE0DD0UL /* Big-endian 0xD00DFEED on RV32 LE    */

static uint8_t pkt_buf[4096];

/* Compact Sipeed 1.14" ST7789V3 init table: [cmd, nargs, arg0..arg(n-1)], 0x00=end */
static const uint8_t st7789_init_seq[] = {
    0x36, 1, 0x70, /* MADCTL: Landscape 240x135 */
    0x3A, 1, 0x05, /* COLMOD: 16-bit RGB565 */
    0xB2, 5, 0x0C, 0x0C, 0x00, 0x33, 0x33,
    0xB7, 1, 0x35,
    0xBB, 1, 0x19,
    0xC0, 1, 0x2C,
    0xC2, 1, 0x01,
    0xC3, 1, 0x12,
    0xC4, 1, 0x20,
    0xC6, 1, 0x0F,
    0xD0, 2, 0xA4, 0xA1,
    0xE0, 14, 0xD0, 0x04, 0x0D, 0x11, 0x13, 0x2B, 0x3F,
              0x54, 0x4C, 0x18, 0x0D, 0x0B, 0x1F, 0x23,
    0xE1, 14, 0xD0, 0x04, 0x0C, 0x11, 0x13, 0x2C, 0x3F,
              0x44, 0x51, 0x2F, 0x1F, 0x1F, 0x20, 0x23,
    0x21, 0,       /* INVON */
    0x29, 0,       /* DISPON */
    0x2A, 4, 0x00, 0x28, 0x01, 0x17, /* CASET 40..279 */
    0x2B, 4, 0x00, 0x35, 0x00, 0xBB, /* RASET 53..187 */
    0x00
};

static __attribute__((noinline)) void delay_us(uint32_t us) {
    uint32_t t0 = REG32(CLINT_MTIME_LO);
    while ((REG32(CLINT_MTIME_LO) - t0) < us) {}
}

static __attribute__((noinline)) void uart_putc(uint8_t c) {
    while (!(REG32(UART_LSR) & 0x20u)) {}
    REG32(UART_THR) = c;
}

static __attribute__((noinline)) void uart_puts(const char *s) {
    while (*s) uart_putc((uint8_t)*s++);
}

static inline int uart_rx_ready(void) {
    return (REG32(UART_LSR) & 0x01u) != 0;
}

static __attribute__((noinline)) uint8_t uart_getc(void) {
    while (!uart_rx_ready()) {}
    return (uint8_t)REG32(UART_RBR);
}

static inline uint32_t uart_get32(void) {
    uint32_t v = 0;
    for (int i = 0; i < 32; i += 8) v |= ((uint32_t)uart_getc() << i);
    return v;
}

static void uart_set_div(uint32_t div) {
    while (!(REG32(UART_LSR) & 0x40u)) {}
    REG32(UART_LCR) = 0x83u;
    REG32(UART_DLL) = div & 0xFFu;
    REG32(UART_DLM) = (div >> 8) & 0xFFu;
    REG32(UART_LCR) = 0x03u;
}

static __attribute__((noinline)) uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n) {
    while (n--) {
        crc ^= *p++;
        for (int b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u));
    }
    return crc;
}

static inline uint32_t crc32_calc(const uint8_t *p, uint32_t n) {
    return ~crc32_update(0xFFFFFFFFu, p, n);
}

/* SPI0 Flash Command Helpers */
static __attribute__((noinline)) void spi0_ctrl(uint32_t v) {
    REG32(SPI0_CTRL) = v;
}

static __attribute__((noinline)) uint8_t spi0_xfer(uint8_t b) {
    REG32(SPI0_TX) = b;
    while (REG32(SPI0_STAT) & 0x01u) {}
    return (uint8_t)REG32(SPI0_RX);
}

static __attribute__((noinline)) void spi0_start(uint8_t cmd) {
    spi0_ctrl(0x04u);
    spi0_xfer(cmd);
}

static __attribute__((noinline)) void spi0_exit_crm(void) {
    /* P25Q32H 0xBB Dual-I/O CRM requires 16 SCLKs (12 addr + 4 mode with IO0=1 -> M4=1) to exit! */
    spi0_start(0xFFu);
    spi0_xfer(0xFFu);
    spi0_ctrl(0x0Cu);
}

static uint32_t flash_jedec_id(void) {
    spi0_start(0x9Fu);
    uint32_t id = 0;
    for (int i = 0; i < 3; i++) id = (id << 8) | spi0_xfer(0xFFu);
    spi0_ctrl(0x0Cu);
    spi0_ctrl(0x0Bu);
    return id;
}

static __attribute__((noinline)) void flash_finish(void) {
    spi0_ctrl(0x0Cu);
    for (;;) {
        spi0_start(0x05u);
        uint8_t sr = spi0_xfer(0xFFu);
        spi0_ctrl(0x0Cu);
        if (!(sr & 0x01u)) break;
    }
    spi0_ctrl(0x0Bu);
}

static __attribute__((noinline)) void flash_wren_cmd_addr(uint8_t cmd, uint32_t off) {
    spi0_start(0x06u);
    spi0_ctrl(0x0Cu);
    spi0_start(cmd);
    spi0_xfer((off >> 16) & 0xFFu);
    spi0_xfer((off >> 8) & 0xFFu);
    spi0_xfer(off & 0xFFu);
}

static void flash_erase_sector(uint32_t off) {
    flash_wren_cmd_addr(0x20u, off);
    flash_finish();
}

static void flash_prog_page(uint32_t off, const uint8_t *data, uint32_t len) {
    flash_wren_cmd_addr(0x02u, off);
    for (uint32_t i = 0; i < len; i++) spi0_xfer(data[i]);
    flash_finish();
}

static __attribute__((noinline)) void lcd_send_byte(uint8_t b, uint32_t dc) {
    /* [4]=RST_N=1, [3]=DC, [2]=CS_N=0, [7:5]=CLK_DIV=1 (safe init speed) */
    REG32(LCD_CTRL) = 0x30u | dc;
    REG32(LCD_TX)   = b;
    while (REG32(LCD_STAT) & 0x01u) {}
    REG32(LCD_CTRL) = 0x34u | dc; /* CS_N = 1 */
}

static __attribute__((noinline)) void word_fill(volatile uint32_t *d, uint32_t v, uint32_t n) {
    while (n--) *d++ = v;
}

static __attribute__((noinline)) void word_copy(volatile uint32_t *d, const uint32_t *s, uint32_t n) {
    while (n--) *d++ = *s++;
}

static void init_dual_display(void) {
    /* 1) Hardware reset ST7789V3 & SLPOUT (datasheet timing) */
    REG32(LCD_CTRL) = 0x24u; /* RST_N=0, CS_N=1 */
    delay_us(5000u);
    REG32(LCD_CTRL) = 0x34u; /* RST_N=1, CS_N=1 */
    delay_us(20000u);
    lcd_send_byte(0x11u, 0u); /* SLPOUT */
    delay_us(120000u);

    for (const uint8_t *p = st7789_init_seq; *p; ) {
        lcd_send_byte(*p++, 0u);
        for (uint8_t n = *p++; n--; ) lcd_send_byte(*p++, 8u);
    }

    /* 2) Clear FB0 (HDMI 320x240) to black & FB1 (IPS 240x135) to deep navy */
    word_fill((volatile uint32_t *)ZEP_FB0_HDMI_BASE, 0x00000000u, 320u * 240u / 2u);
    word_fill((volatile uint32_t *)ZEP_FB1_IPS_BASE,  0x00080008u, 240u * 135u / 2u);

    /* 3) Enable autonomous PSRAM scanout on both HDMI (/dev/fb1) & ST7789 IPS (/dev/fb0) */
    REG32(HDMI_FB)   = ZEP_FB0_HDMI_BASE;
    REG32(HDMI_CTRL) = 0x01u; /* FB_EN=1 */
    REG32(LCD_FB)    = ZEP_FB1_IPS_BASE;
    /* AUTO_SCAN=1, RST_N=1, CLK_DIV=1, CONT_SCAN=0 (0-BSRAM ips_dirty!) */
    REG32(LCD_CTRL)  = 0x31u;
}

/* Evict sets 0..3 from 8 KB 2-Way D-Cache so Flash calibration reads real P25Q32H silicon! */
static __attribute__((noinline)) void dcache_evict_sets0to3(void) {
    for (uint32_t a = 0x80000000u; a < 0x80003000u; a += 32u)
        (void)REG32(a);
}

/* Auto-calibrate P25Q32H Flash XIP: try Mode 2 (2x 0xBB CRM), fallback Mode 1 (1x 0xBB), else Mode 0 */
static void calibrate_flash_xip(void) {
    spi0_ctrl(0x02u); /* PF_EN=1, SPEED=00, PHASE=0 */
    dcache_evict_sets0to3();
    uint32_t golden = crc32_calc((const uint8_t *)FLASH_LINUX_XIP, 128u);

    for (uint32_t spd = 2u; spd >= 1u; spd--) {
        uint32_t best_start = 0, best_len = 0, cur_start = 0, cur_len = 0;
        for (uint32_t ph = 0; ph < 8u; ph++) {
            spi0_exit_crm();
            spi0_ctrl(0x02u | (spd << 4) | (ph << 6));
            dcache_evict_sets0to3();
            if (crc32_calc((const uint8_t *)FLASH_LINUX_XIP, 128u) == golden) {
                if (cur_len == 0) cur_start = ph;
                if (++cur_len > best_len) { best_len = cur_len; best_start = cur_start; }
            } else {
                cur_len = 0;
            }
        }
        if (best_len) {
            uint32_t best_ph = best_start + (best_len >> 1);
            spi0_exit_crm();
            spi0_ctrl(0x02u | (spd << 4) | (best_ph << 6));
            uart_puts(spd == 2u ? "XIP2:" : "XIP1:");
            uart_putc((uint8_t)('0' + best_ph));
            uart_puts("\r\n");
            return;
        }
    }
    spi0_exit_crm();
    spi0_ctrl(0x02u);
    uart_puts("XIP0\r\n");
}

static __attribute__((noinline)) void send_resp(uint8_t seq, uint8_t status, const uint8_t *data, uint16_t len) {
    uint8_t hdr[6] = { status ? 0x45u : 0x4Fu, status ? 0x52u : 0x4Bu, seq, status, (uint8_t)len, (uint8_t)(len >> 8) };
    for (int i = 0; i < 6; i++) uart_putc(hdr[i]);
    for (uint16_t i = 0; i < len; i++) uart_putc(data[i]);
    uint32_t crc = ~crc32_update(crc32_update(0xFFFFFFFFu, hdr, 6u), data, len);
    for (int i = 0; i < 4; i++) { uart_putc((uint8_t)crc); crc >>= 8; }
}

static void jump_to(uint32_t entry, uint32_t dtb_pa) {
    __asm__ volatile("fence.i");
    ((void (*)(uint32_t, uint32_t))entry)(0u, dtb_pa);
}

static void download_server(void) {
    REG32(GPIO_DIR) = 0x3Fu;
    REG32(GPIO_OUT) = 0x15u;
    uart_puts("ZEP-DL\r\n");

    for (;;) {
        if (uart_getc() != 0x5Au || uart_getc() != 0x45u) continue;

        uint32_t hw[2];
        uint8_t *hdr = (uint8_t *)hw;
        for (int i = 0; i < 8; i++) hdr[i] = uart_getc();
        uint8_t  seq  = hdr[0];
        uint8_t  cmd  = hdr[1];
        uint32_t addr = (hw[0] >> 16) | (hw[1] << 16);
        uint16_t len  = (uint16_t)(hw[1] >> 16);
        if (len > 4096u) { send_resp(seq, 1, 0, 0); continue; }

        uint16_t rx_len = (cmd == 0x03u || cmd == 0x06u || cmd == 0x08u) ? len : 0u;
        for (uint16_t i = 0; i < rx_len; i++) pkt_buf[i] = uart_getc();
        uint32_t rx_crc = uart_get32();

        if (~crc32_update(crc32_update(0xFFFFFFFFu, hdr, 8u), pkt_buf, rx_len) != rx_crc) {
            send_resp(seq, 2, 0, 0);
            continue;
        }

        if (cmd == 0x01u) {
            uint32_t info[3] = { REG32(SYS_BOOT), flash_jedec_id(), 8u };
            send_resp(seq, 0, (const uint8_t *)info, 12);
        } else if (cmd == 0x04u) {
            send_resp(seq, 0, (const uint8_t *)addr, len);
        } else if (cmd == 0x07u) {
            uint32_t v = crc32_calc((const uint8_t *)(ZEP_FLASH_XIP_BASE + addr), len);
            send_resp(seq, 0, (const uint8_t *)&v, 4);
        } else if (cmd == 0x02u || cmd == 0x03u || cmd == 0x05u || cmd == 0x06u || cmd == 0x08u) {
            if (cmd == 0x03u) {
                volatile uint8_t *dst = (volatile uint8_t *)addr;
                for (uint16_t i = 0; i < len; i++) dst[i] = pkt_buf[i];
            } else if (cmd == 0x05u) {
                for (uint16_t s = 0; s < len; s++) flash_erase_sector(addr + ((uint32_t)s << 12));
            } else if (cmd == 0x06u) {
                for (uint32_t off = 0; off < len; off += 256u) {
                    uint32_t chunk = (len - off > 256u) ? 256u : (len - off);
                    flash_prog_page(addr + off, pkt_buf + off, chunk);
                }
            }
            send_resp(seq, 0, 0, 0);
            if (cmd == 0x02u) {
                uart_set_div(addr);
            } else if (cmd == 0x08u) {
                while (!(REG32(UART_LSR) & 0x40u)) {}
                jump_to(addr, (len >= 4) ? *(uint32_t *)pkt_buf : RAM_DTB_ADDR);
            }
        } else {
            send_resp(seq, 3, 0, 0);
        }
    }
}

void bootrom_main(void) {
    REG32(UART_FCR)     = 0x07u;
    REG32(SYS_BOOT)     = (8u << 8);
    REG32(SYS_SCRATCH1) = (8u << 20);
    spi0_exit_crm();

    uart_puts("\r\nZEP2\r\n");

    if (REG32(SYS_BOOT) & 0x01u)
        download_server();

    spi0_ctrl(0x0Bu);

    if ((REG32(FLASH_LINUX_XIP) + 1u) > 1u) {
        calibrate_flash_xip();

        if (REG32(FLASH_DTB) == FDT_MAGIC_LE) {
            uart_puts("LX\r\n");
            init_dual_display();
            word_copy((volatile uint32_t *)RAM_OPENSBI_ADDR, (const uint32_t *)FLASH_OPENSBI, FLASH_OPENSBI_SZ / 4u);
            word_copy((volatile uint32_t *)RAM_DTB_ADDR, (const uint32_t *)FLASH_DTB, FLASH_DTB_SZ / 4u);
            jump_to(RAM_OPENSBI_ADDR, RAM_DTB_ADDR);
        }

        uart_puts("XIP\r\n");
        jump_to(FLASH_LINUX_XIP, FLASH_DTB);
    }

    download_server();
}
