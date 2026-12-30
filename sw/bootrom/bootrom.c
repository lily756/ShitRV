/* ZEP-RV32 4 KB BootROM Firmware
 * - Initializes BL702 UART0 (115200 8N1)
 * - Auto-detects total RAM (8 MB internal + 16/32 MB external 4x ESP-PSRAM64H)
 * - Checks Force-Download pin (S2 / Pin 25) + brief sync window
 * - Serves CRC32 binary loader protocol up to 3 Mbps (RAM + 4 MB P25Q32U Flash)
 * - Linux XIP Boot (DTB magic 0xEDFE0DD0 @ 0x203F_C000):
 *     1) Runs proven Sipeed 1.14" ST7789V3 IPS init + clears FB0/FB1 + enables HDMI & IPS scanout
 *     2) Copies OpenSBI fw_jump.bin (0x203B_0000 -> 0x8072_0000, 304 KB)
 *     3) Copies DTB (0x203F_C000 -> 0x8078_0000, 16 KB) & dynamically patches /memory size (8/24/40 MB)
 *     4) Jumps to OpenSBI at 0x8072_0000(0, 0x8078_0000) -> Linux 6.6 XIP @ 0x2000_0000!
 * - Bare-Metal Fallback: if no DTB at 0x203F_C000 but code at 0x2000_0000, jumps to 0x2000_0000 (selftest).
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

/* External 4x ESP-PSRAM64H */
#define QPSRAM_CTRL (ZEP_PSRAM_EXT_CTRL_BASE + 0x00)
#define QPSRAM_CMD  (ZEP_PSRAM_EXT_CTRL_BASE + 0x04)
#define QPSRAM_ID   (ZEP_PSRAM_EXT_CTRL_BASE + 0x08)
#define QPSRAM_STAT (ZEP_PSRAM_EXT_CTRL_BASE + 0x0C)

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

/* Exact real-board-verified Sipeed 1.14" ST7789V3 init table (0x00xx=cmd, 0x01xx=data) */
static const uint16_t st7789_init_seq[] = {
    0x036, 0x170, /* MADCTL: Landscape 240x135 */
    0x03A, 0x105, /* COLMOD: 16-bit RGB565 */
    0x0B2, 0x10C, 0x10C, 0x100, 0x133, 0x133,
    0x0B7, 0x135,
    0x0BB, 0x119,
    0x0C0, 0x12C,
    0x0C2, 0x101,
    0x0C3, 0x112,
    0x0C4, 0x120,
    0x0C6, 0x10F,
    0x0D0, 0x1A4, 0x1A1,
    0x0E0, 0x1D0, 0x104, 0x10D, 0x111, 0x113, 0x12B, 0x13F,
           0x154, 0x14C, 0x118, 0x10D, 0x10B, 0x11F, 0x123,
    0x0E1, 0x1D0, 0x104, 0x10C, 0x111, 0x113, 0x12C, 0x13F,
           0x144, 0x151, 0x12F, 0x11F, 0x11F, 0x120, 0x123,
    0x021,        /* INVON */
    0x029,        /* DISPON */
    0x02A, 0x100, 0x128, 0x101, 0x117, /* CASET 40..279 */
    0x02B, 0x100, 0x135, 0x100, 0x1BB  /* RASET 53..187 */
};

static inline void delay_us(uint32_t us) {
    uint32_t t0 = REG32(CLINT_MTIME_LO);
    while ((REG32(CLINT_MTIME_LO) - t0) < us) {}
}

static inline void uart_putc(uint8_t c) {
    while (!(REG32(UART_LSR) & 0x20u)) {}
    REG32(UART_THR) = c;
}

static void uart_puts(const char *s) {
    while (*s) uart_putc((uint8_t)*s++);
}

static inline int uart_rx_ready(void) {
    return (REG32(UART_LSR) & 0x01u) != 0;
}

static inline uint8_t uart_getc(void) {
    while (!uart_rx_ready()) {}
    return (uint8_t)REG32(UART_RBR);
}

static void uart_set_div(uint32_t div) {
    while (!(REG32(UART_LSR) & 0x40u)) {}
    REG32(UART_LCR) = 0x83u;
    REG32(UART_DLL) = div & 0xFFu;
    REG32(UART_DLM) = (div >> 8) & 0xFFu;
    REG32(UART_LCR) = 0x03u;
}

static uint32_t crc32_calc(const uint8_t *p, uint32_t n) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < n; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++)
            crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u));
    }
    return ~crc;
}

/* SPI0 Flash Command Helpers */
static void spi0_cmd_mode(int en, int cs_n) {
    REG32(SPI0_CTRL) = (en ? 0x04u : 0x03u) | (cs_n ? 0x08u : 0x00u);
}

static uint8_t spi0_xfer(uint8_t b) {
    REG32(SPI0_TX) = b;
    while (REG32(SPI0_STAT) & 0x01u) {}
    return (uint8_t)REG32(SPI0_RX);
}

static uint32_t flash_jedec_id(void) {
    spi0_cmd_mode(1, 0);
    spi0_xfer(0x9Fu);
    uint32_t b0 = spi0_xfer(0xFFu);
    uint32_t b1 = spi0_xfer(0xFFu);
    uint32_t b2 = spi0_xfer(0xFFu);
    uint32_t id = (b0 << 16) | (b1 << 8) | b2;
    spi0_cmd_mode(1, 1);
    spi0_cmd_mode(0, 1);
    return id;
}

static void flash_wait_wip(void) {
    for (;;) {
        spi0_cmd_mode(1, 0);
        spi0_xfer(0x05u);
        uint8_t sr = spi0_xfer(0xFFu);
        spi0_cmd_mode(1, 1);
        if (!(sr & 0x01u)) break;
    }
}

static void flash_wren(void) {
    spi0_cmd_mode(1, 0);
    spi0_xfer(0x06u);
    spi0_cmd_mode(1, 1);
}

static void flash_erase_sector(uint32_t off) {
    flash_wren();
    spi0_cmd_mode(1, 0);
    spi0_xfer(0x20u);
    spi0_xfer((off >> 16) & 0xFFu);
    spi0_xfer((off >> 8) & 0xFFu);
    spi0_xfer(off & 0xFFu);
    spi0_cmd_mode(1, 1);
    flash_wait_wip();
    spi0_cmd_mode(0, 1);
}

static void flash_prog_page(uint32_t off, const uint8_t *data, uint32_t len) {
    flash_wren();
    spi0_cmd_mode(1, 0);
    spi0_xfer(0x02u);
    spi0_xfer((off >> 16) & 0xFFu);
    spi0_xfer((off >> 8) & 0xFFu);
    spi0_xfer(off & 0xFFu);
    for (uint32_t i = 0; i < len; i++) spi0_xfer(data[i]);
    spi0_cmd_mode(1, 1);
    flash_wait_wip();
    spi0_cmd_mode(0, 1);
}

static void lcd_send_item(uint16_t item) {
    /* [4]=RST_N=1, [3]=DC, [2]=CS_N=0, [7:5]=CLK_DIV=1 (safe init speed) */
    uint32_t dc = (item & 0x100u) ? 0x08u : 0x00u;
    REG32(LCD_CTRL) = 0x30u | dc;
    REG32(LCD_TX)   = item & 0xFFu;
    while (REG32(LCD_STAT) & 0x01u) {}
    REG32(LCD_CTRL) = 0x34u | dc; /* CS_N = 1 */
}

static void init_dual_display(void) {
    /* 1) Hardware reset ST7789V3 & SLPOUT (datasheet timing, skipped only if fast) */
    REG32(LCD_CTRL) = 0x24u; /* RST_N=0, CS_N=1 */
    delay_us(5000u);
    REG32(LCD_CTRL) = 0x34u; /* RST_N=1, CS_N=1 */
    delay_us(20000u);
    lcd_send_item(0x011u);   /* SLPOUT */
    delay_us(120000u);

    for (uint32_t i = 0; i < (sizeof(st7789_init_seq) / sizeof(st7789_init_seq[0])); i++)
        lcd_send_item(st7789_init_seq[i]);

    /* 2) Clear FB0 (HDMI 320x240) to black & FB1 (IPS 240x135) to deep navy */
    volatile uint32_t *fb0 = (volatile uint32_t *)ZEP_FB0_HDMI_BASE;
    for (uint32_t i = 0; i < (320u * 240u / 2u); i++) fb0[i] = 0x00000000u;
    volatile uint32_t *fb1 = (volatile uint32_t *)ZEP_FB1_IPS_BASE;
    for (uint32_t i = 0; i < (240u * 135u / 2u); i++) fb1[i] = 0x00080008u;

    /* 3) Enable autonomous PSRAM scanout on both HDMI (/dev/fb0) & ST7789 IPS (/dev/fb1) */
    REG32(HDMI_FB)   = ZEP_FB0_HDMI_BASE;
    REG32(HDMI_CTRL) = 0x01u; /* FB_EN=1 */
    REG32(LCD_FB)    = ZEP_FB1_IPS_BASE;
    REG32(LCD_CTRL)  = 0x11u; /* AUTO_SCAN=1, RST_N=1, CLK_DIV=0 (18 MHz pure-FF SPI!) */
}

/* Probe External 4x ESP-PSRAM64H (Rank 0 & Rank 1) -> returns total RAM in MB (8, 24, or 40) */
static uint32_t probe_psram_mb(void) {
    uint32_t mb = 8u;
    uint32_t ctrl = (6u << 8) | (1u << 3);
    for (uint32_t rank = 0; rank < 2; rank++) {
        REG32(QPSRAM_CMD) = 0x200u | (rank << 8) | 0x9Fu;
        while (REG32(QPSRAM_STAT) & 1u) {}
        if (REG32(QPSRAM_ID) == 0x0D5D0D5Du) {
            REG32(QPSRAM_CMD) = 0x200u | (rank << 8) | 0x35u;
            while (REG32(QPSRAM_STAT) & 1u) {}
            ctrl |= (1u << rank) | 0x04u;
            mb += 16u;
        }
    }
    REG32(QPSRAM_CTRL) = ctrl;
    REG32(SYS_BOOT) = (mb << 8);
    REG32(SYS_SCRATCH1) = mb << 20;
    return mb;
}

static inline uint32_t bswap32(uint32_t v) {
    return ((v & 0xFFu) << 24) | ((v & 0xFF00u) << 8) |
           ((v >> 8) & 0xFF00u) | ((v >> 24) & 0xFFu);
}

static void send_resp(uint8_t ok, uint8_t seq, uint8_t status, const uint8_t *data, uint16_t len) {
    uint8_t hdr[6];
    hdr[0] = ok ? 0x4Fu : 0x45u;
    hdr[1] = ok ? 0x4Bu : 0x52u;
    hdr[2] = seq;
    hdr[3] = status;
    hdr[4] = (uint8_t)(len & 0xFFu);
    hdr[5] = (uint8_t)(len >> 8);
    uint32_t crc = 0xFFFFFFFFu;
    for (int i = 0; i < 6; i++) {
        uart_putc(hdr[i]);
        crc ^= hdr[i];
        for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u));
    }
    for (uint16_t i = 0; i < len; i++) {
        uart_putc(data[i]);
        crc ^= data[i];
        for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u));
    }
    crc = ~crc;
    for (int i = 0; i < 4; i++) uart_putc((uint8_t)((crc >> (8 * i)) & 0xFFu));
}

static void jump_to(uint32_t entry, uint32_t dtb_pa) {
    __asm__ volatile("fence.i");
    void (*fn)(uint32_t, uint32_t) = (void (*)(uint32_t, uint32_t))entry;
    fn(0u, dtb_pa);
}

static void download_server(uint32_t ram_mb) {
    REG32(GPIO_DIR) = 0x3Fu;
    REG32(GPIO_OUT) = 0x15u;
    uart_puts("ZEP-DL\r\n");

    for (;;) {
        if (uart_getc() != 0x5Au) continue;
        if (uart_getc() != 0x45u) continue;

        uint8_t hdr[8];
        for (int i = 0; i < 8; i++) hdr[i] = uart_getc();
        uint8_t  seq  = hdr[0];
        uint8_t  cmd  = hdr[1];
        uint32_t addr = (uint32_t)hdr[2] | ((uint32_t)hdr[3] << 8) |
                        ((uint32_t)hdr[4] << 16) | ((uint32_t)hdr[5] << 24);
        uint16_t len  = (uint16_t)hdr[6] | ((uint16_t)hdr[7] << 8);
        if (len > 4096u) { send_resp(0, seq, 1, 0, 0); continue; }

        int has_rx_payload = (cmd == 0x03u || cmd == 0x06u || cmd == 0x08u);
        uint16_t rx_len = has_rx_payload ? len : 0u;
        for (uint16_t i = 0; i < rx_len; i++) pkt_buf[i] = uart_getc();
        uint32_t c0 = uart_getc();
        uint32_t c1 = uart_getc();
        uint32_t c2 = uart_getc();
        uint32_t c3 = uart_getc();
        uint32_t rx_crc = c0 | (c1 << 8) | (c2 << 16) | (c3 << 24);

        uint32_t crc = 0xFFFFFFFFu;
        for (int i = 0; i < 8; i++) {
            crc ^= hdr[i];
            for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u));
        }
        for (uint16_t i = 0; i < rx_len; i++) {
            crc ^= pkt_buf[i];
            for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u));
        }
        if (~crc != rx_crc) {
            uint32_t dbg[4];
            dbg[0] = ~crc;
            dbg[1] = rx_crc;
            dbg[2] = (uint32_t)hdr[0] | ((uint32_t)hdr[1] << 8) | ((uint32_t)hdr[2] << 16) | ((uint32_t)hdr[3] << 24);
            dbg[3] = (uint32_t)hdr[4] | ((uint32_t)hdr[5] << 8) | ((uint32_t)hdr[6] << 16) | ((uint32_t)hdr[7] << 24);
            send_resp(0, seq, 2, (const uint8_t *)dbg, 16);
            continue;
        }

        switch (cmd) {
        case 0x01: {
            uint32_t info[3] = { REG32(SYS_BOOT), flash_jedec_id(), ram_mb };
            send_resp(1, seq, 0, (const uint8_t *)info, 12);
            break;
        }
        case 0x02:
            send_resp(1, seq, 0, 0, 0);
            uart_set_div(addr);
            break;
        case 0x03: {
            volatile uint8_t *dst = (volatile uint8_t *)addr;
            for (uint16_t i = 0; i < len; i++) dst[i] = pkt_buf[i];
            send_resp(1, seq, 0, 0, 0);
            break;
        }
        case 0x04:
            send_resp(1, seq, 0, (const uint8_t *)addr, len);
            break;
        case 0x05:
            for (uint16_t s = 0; s < len; s++) flash_erase_sector(addr + ((uint32_t)s << 12));
            send_resp(1, seq, 0, 0, 0);
            break;
        case 0x06:
            for (uint32_t off = 0; off < len; off += 256u) {
                uint32_t chunk = (len - off > 256u) ? 256u : (len - off);
                flash_prog_page(addr + off, pkt_buf + off, chunk);
            }
            send_resp(1, seq, 0, 0, 0);
            break;
        case 0x07: {
            uint32_t v = crc32_calc((const uint8_t *)(ZEP_FLASH_XIP_BASE + addr), len);
            send_resp(1, seq, 0, (const uint8_t *)&v, 4);
            break;
        }
        case 0x08: {
            uint32_t dtb = (len >= 4) ? *(uint32_t *)pkt_buf : RAM_DTB_ADDR;
            send_resp(1, seq, 0, 0, 0);
            while (!(REG32(UART_LSR) & 0x40u)) {}
            jump_to(addr, dtb);
            break;
        }
        default:
            send_resp(0, seq, 3, 0, 0);
            break;
        }
    }
}

void bootrom_main(void) {
    while (!(REG32(SYS_BOOT) & 0x02u)) {}

    REG32(UART_FCR) = 0x07u;
    uint32_t ram_mb = probe_psram_mb();

    uart_puts("\r\n[ZEP-RV32] BootROM\r\n");

    if (REG32(SYS_BOOT) & 0x01u)
        download_server(ram_mb);

    uint32_t t0 = REG32(CLINT_MTIME_LO);
    while ((REG32(CLINT_MTIME_LO) - t0) < 2000u) {
        if (uart_rx_ready() && uart_getc() == 0x5Au)
            download_server(ram_mb);
    }

    spi0_cmd_mode(0, 1);

    /* 1) Linux XIP Boot Path: valid FDT magic at 0x203F_C000 */
    if (REG32(FLASH_DTB) == FDT_MAGIC_LE) {
        uart_puts("[ZEP-RV32] Linux XIP Boot\r\n");
        init_dual_display();

        /* Copy OpenSBI fw_jump.bin from Flash 0x203B_0000 -> RAM 0x8072_0000 */
        const uint32_t *src = (const uint32_t *)FLASH_OPENSBI;
        volatile uint32_t *dst = (volatile uint32_t *)RAM_OPENSBI_ADDR;
        for (uint32_t i = 0; i < (FLASH_OPENSBI_SZ / 4u); i++)
            dst[i] = src[i];

        /* Copy DTB from Flash 0x203F_C000 -> RAM 0x8078_0000 & patch /memory size */
        const uint32_t *dsrc = (const uint32_t *)FLASH_DTB;
        volatile uint32_t *ddst = (volatile uint32_t *)RAM_DTB_ADDR;
        uint32_t dtb_words = (bswap32(dsrc[1]) + 3u) >> 2;
        if (dtb_words > (FLASH_DTB_SZ / 4u)) dtb_words = FLASH_DTB_SZ / 4u;
        for (uint32_t i = 0; i < dtb_words; i++)
            ddst[i] = dsrc[i];

        /* Dynamic RAM size patch: find <0x80000000 0x00800000> (BE) in DTB -> patch to ram_mb MB */
        if (ram_mb != 8u) {
            uint32_t be_base = bswap32(0x80000000u);
            uint32_t be_8mb  = bswap32(0x00800000u);
            uint32_t be_new  = bswap32(ram_mb << 20);
            for (uint32_t i = 0; i + 1u < dtb_words; i++) {
                if (ddst[i] == be_base && ddst[i + 1u] == be_8mb) {
                    ddst[i + 1u] = be_new;
                    break;
                }
            }
        }
        jump_to(RAM_OPENSBI_ADDR, RAM_DTB_ADDR);
    }

    /* 2) Bare-metal XIP Fallback (e.g., soc_selftest_flash.bin @ 0x2000_0000) */
    uint32_t w0 = REG32(FLASH_LINUX_XIP);
    if (w0 != 0xFFFFFFFFu && w0 != 0x00000000u) {
        uart_puts("[ZEP-RV32] XIP Boot\r\n");
        jump_to(FLASH_LINUX_XIP, FLASH_DTB);
    }

    download_server(ram_mb);
}
