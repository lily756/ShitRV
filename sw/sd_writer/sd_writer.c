/* ZEP-RV32 RAM-Resident TF/microSD Flasher Stub (loaded to 0x8000_0000 via BootROM RAM_WRITE + JUMP)
 * Zero BootROM size overhead, zero FPGA LUT overhead!
 * Shares identical framed CRC32 protocol (0x5A 0x45 + seq/cmd/addr/len + payload + CRC32) at active UART0 baud.
 *
 * Commands:
 *   0x10 SD_INIT       : Init SPI1 TF card (CMD0/8/55/41/58/16), returns {uint32_t sd_hc, uint32_t ocr}
 *   0x11 SD_WRITE_BLK  : addr=LBA, len=bytes (512..4096, mult of 512), writes payload via CMD25
 *   0x12 SD_ZERO_RANGE : addr=LBA, len=sector_count (0 payload), writes all-zero sectors locally via CMD25
 *   0x13 SD_CRC_RANGE  : addr=LBA, len=sector_count (0 payload), reads sectors via CMD18 & returns CRC32
 */
#include <stdint.h>
#include "../include/soc_regs.h"

#define REG32(a) (*(volatile uint32_t *)(a))

/* UART0 NS16550A (reg-shift=2) */
#define UART_RBR (ZEP_UART0_BASE + 0x00)
#define UART_THR (ZEP_UART0_BASE + 0x00)
#define UART_LSR (ZEP_UART0_BASE + 0x14)

/* GPIO */
#define GPIO_DIR (ZEP_GPIO_BASE + 0x00)
#define GPIO_OUT (ZEP_GPIO_BASE + 0x04)

/* SPI1 TF Card (OpenCores tiny-spi + CS_CTRL) */
#define SPI1_RX   (ZEP_SPI1_SD_BASE + 0x00)
#define SPI1_TX   (ZEP_SPI1_SD_BASE + 0x04)
#define SPI1_STAT (ZEP_SPI1_SD_BASE + 0x08)
#define SPI1_CTRL (ZEP_SPI1_SD_BASE + 0x0C)
#define SPI1_BAUD (ZEP_SPI1_SD_BASE + 0x10)
#define SPI1_CS   (ZEP_SPI1_SD_BASE + 0x14)

static uint8_t  pkt_buf[4096];
static uint32_t g_sd_hc;
static uint32_t g_sd_ocr;

static void uart_putc(uint8_t c) {
    while (!(REG32(UART_LSR) & 0x20u)) {}
    REG32(UART_THR) = c;
}

static void uart_puts(const char *s) {
    while (*s) uart_putc((uint8_t)*s++);
}

static uint8_t uart_getc(void) {
    while (!(REG32(UART_LSR) & 0x01u)) {}
    return (uint8_t)REG32(UART_RBR);
}

static uint32_t uart_get32(void) {
    uint32_t v = 0;
    for (int i = 0; i < 32; i += 8) v |= ((uint32_t)uart_getc() << i);
    return v;
}

static inline uint32_t crc32_byte(uint32_t crc, uint8_t b) {
    crc ^= b;
    for (int k = 0; k < 8; k++)
        crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1u));
    return crc;
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t n) {
    while (n--) crc = crc32_byte(crc, *p++);
    return crc;
}

static void send_resp(uint8_t seq, uint8_t status, const uint8_t *data, uint16_t len) {
    uint8_t hdr[6] = {
        status ? 0x45u : 0x4Fu,
        status ? 0x52u : 0x4Bu,
        seq, status, (uint8_t)len, (uint8_t)(len >> 8)
    };
    for (int i = 0; i < 6; i++) uart_putc(hdr[i]);
    for (uint16_t i = 0; i < len; i++) uart_putc(data[i]);
    uint32_t crc = ~crc32_update(crc32_update(0xFFFFFFFFu, hdr, 6u), data, len);
    for (int i = 0; i < 4; i++) { uart_putc((uint8_t)crc); crc >>= 8; }
}

/* --- SPI1 Low-Level Helpers --- */
static inline uint8_t spi1_xfer(uint8_t b) {
    while (!(REG32(SPI1_STAT) & 0x02u)) {} /* TXR */
    REG32(SPI1_TX) = b;
    while (!(REG32(SPI1_STAT) & 0x01u)) {} /* TXE */
    return (uint8_t)REG32(SPI1_RX);
}

static void sd_deselect(void) {
    REG32(SPI1_CS) = 1u;
    spi1_xfer(0xFFu);
}

static int sd_wait_ready(uint32_t limit) {
    for (uint32_t i = 0; i < limit; i++) {
        if (spi1_xfer(0xFFu) == 0xFFu) return 1;
    }
    return 0;
}

static uint8_t sd_cmd_keep_cs(uint8_t cmd, uint32_t arg, uint8_t crc) {
    if (cmd != 0u && cmd != 12u) {
        if (!sd_wait_ready(100000u)) return 0xFFu;
    }
    spi1_xfer(0x40u | cmd);
    spi1_xfer((uint8_t)(arg >> 24));
    spi1_xfer((uint8_t)(arg >> 16));
    spi1_xfer((uint8_t)(arg >> 8));
    spi1_xfer((uint8_t)arg);
    spi1_xfer(crc);
    if (cmd == 12u) spi1_xfer(0xFFu); /* Discard stuff byte */
    for (int i = 0; i < 16; i++) {
        uint8_t r = spi1_xfer(0xFFu);
        if (!(r & 0x80u)) return r;
    }
    return 0xFFu;
}

static uint8_t sd_cmd(uint8_t cmd, uint32_t arg, uint8_t crc) {
    REG32(SPI1_CS) = 0u;
    spi1_xfer(0xFFu);
    uint8_t r = sd_cmd_keep_cs(cmd, arg, crc);
    sd_deselect();
    return r;
}

static int sd_init(void) {
    g_sd_hc  = 0u;
    g_sd_ocr = 0u;

    REG32(SPI1_CTRL) = 0u;
    REG32(SPI1_BAUD) = 47u; /* 36 MHz / (2 * 48) = 375 kHz safe init clock */
    REG32(SPI1_CS)   = 1u;
    for (int i = 0; i < 16; i++) spi1_xfer(0xFFu);

    /* CMD0: Enter SPI Idle */
    uint8_t r = 0xFFu;
    for (int tries = 0; tries < 10; tries++) {
        r = sd_cmd(0u, 0u, 0x95u);
        if (r == 0x01u) break;
    }
    if (r != 0x01u) return -1;

    /* CMD8: Check SDv2 voltage range */
    int sdv2 = 0;
    REG32(SPI1_CS) = 0u;
    spi1_xfer(0xFFu);
    r = sd_cmd_keep_cs(8u, 0x000001AAu, 0x87u);
    if (r == 0x01u) {
        uint32_t r7 = 0u;
        for (int i = 0; i < 4; i++) r7 = (r7 << 8) | spi1_xfer(0xFFu);
        if ((r7 & 0xFFFu) == 0x1AAu) sdv2 = 1;
    }
    sd_deselect();

    /* ACMD41: Wait for card ready */
    int ok = 0;
    for (int tries = 0; tries < 4000; tries++) {
        r = sd_cmd(55u, 0u, 0x65u);
        if (r > 0x01u) continue;
        r = sd_cmd(41u, sdv2 ? 0x40000000u : 0u, 0x77u);
        if (r == 0x00u) { ok = 1; break; }
    }
    if (!ok) return -2;

    /* CMD58: Read OCR & CCS (SDHC/SDXC block addressing vs SDSC byte addressing) */
    if (sdv2) {
        REG32(SPI1_CS) = 0u;
        spi1_xfer(0xFFu);
        r = sd_cmd_keep_cs(58u, 0u, 0xFDu);
        if (r == 0x00u) {
            uint32_t ocr = 0u;
            for (int i = 0; i < 4; i++) ocr = (ocr << 8) | spi1_xfer(0xFFu);
            g_sd_ocr = ocr;
            g_sd_hc  = (ocr >> 30) & 1u;
        }
        sd_deselect();
    }

    if (!g_sd_hc) {
        if (sd_cmd(16u, 512u, 0xFFu) != 0x00u) return -3;
    }

    /* Switch SPI1 to 9.0 MHz (36 MHz / (2 * 2)) — ~1.1 MB/s, rock-solid on all TF cards! */
    REG32(SPI1_BAUD) = 1u;
    return 0;
}

static int sd_write_multi(uint32_t lba, const uint8_t *buf, uint32_t nsec, int zero_fill) {
    if (nsec == 0u) return 0;
    uint32_t addr = g_sd_hc ? lba : (lba << 9);

    REG32(SPI1_CS) = 0u;
    spi1_xfer(0xFFu);
    if (sd_cmd_keep_cs(25u, addr, 0xFFu) != 0x00u) {
        sd_deselect();
        return -1;
    }

    for (uint32_t s = 0; s < nsec; s++) {
        spi1_xfer(0xFFu);
        spi1_xfer(0xFCu); /* Multi-block write start token */
        if (zero_fill) {
            for (int i = 0; i < 512; i++) spi1_xfer(0x00u);
        } else {
            const uint8_t *p = buf + (s << 9);
            for (int i = 0; i < 512; i++) spi1_xfer(p[i]);
        }
        spi1_xfer(0xFFu);
        spi1_xfer(0xFFu);
        uint8_t dr = spi1_xfer(0xFFu);
        if ((dr & 0x1Fu) != 0x05u) {
            sd_deselect();
            return -2;
        }
        if (!sd_wait_ready(400000u)) {
            sd_deselect();
            return -3;
        }
    }

    /* Stop Tran token */
    spi1_xfer(0xFDu);
    spi1_xfer(0xFFu);
    if (!sd_wait_ready(400000u)) {
        sd_deselect();
        return -4;
    }
    sd_deselect();
    return 0;
}

static int sd_crc_sectors(uint32_t lba, uint32_t nsec, uint32_t *out_crc) {
    uint32_t addr = g_sd_hc ? lba : (lba << 9);
    uint32_t crc  = 0xFFFFFFFFu;

    REG32(SPI1_CS) = 0u;
    spi1_xfer(0xFFu);
    if (sd_cmd_keep_cs(18u, addr, 0xFFu) != 0x00u) {
        sd_deselect();
        return -1;
    }

    for (uint32_t s = 0; s < nsec; s++) {
        uint8_t tok = 0xFFu;
        for (uint32_t t = 0; t < 200000u; t++) {
            tok = spi1_xfer(0xFFu);
            if (tok == 0xFEu) break;
        }
        if (tok != 0xFEu) {
            sd_cmd_keep_cs(12u, 0u, 0xFFu);
            sd_deselect();
            return -2;
        }
        for (int i = 0; i < 512; i++) {
            crc = crc32_byte(crc, spi1_xfer(0xFFu));
        }
        spi1_xfer(0xFFu);
        spi1_xfer(0xFFu);
    }

    sd_cmd_keep_cs(12u, 0u, 0xFFu);
    sd_wait_ready(100000u);
    sd_deselect();
    *out_crc = ~crc;
    return 0;
}

void sd_writer_main(void) {
    uint32_t led_state = 0x2Au;
    REG32(GPIO_DIR) = 0x3Fu;
    REG32(GPIO_OUT) = led_state;
    uart_puts("SDW\r\n");

    for (;;) {
        if (uart_getc() != 0x5Au || uart_getc() != 0x45u) continue;

        uint32_t hw[2];
        uint8_t *hdr = (uint8_t *)hw;
        for (int i = 0; i < 8; i++) hdr[i] = uart_getc();
        uint8_t  seq  = hdr[0];
        uint8_t  cmd  = hdr[1];
        uint32_t addr = (hw[0] >> 16) | (hw[1] << 16);
        uint16_t len  = (uint16_t)(hw[1] >> 16);

        uint16_t rx_len = (cmd == 0x11u) ? len : 0u;
        if (rx_len > 4096u) { send_resp(seq, 1, 0, 0); continue; }
        for (uint16_t i = 0; i < rx_len; i++) pkt_buf[i] = uart_getc();
        uint32_t rx_crc = uart_get32();

        if (~crc32_update(crc32_update(0xFFFFFFFFu, hdr, 8u), pkt_buf, rx_len) != rx_crc) {
            send_resp(seq, 2, 0, 0);
            continue;
        }

        led_state ^= 0x10u;
        REG32(GPIO_OUT) = led_state;

        if (cmd == 0x10u) {
            int rc = sd_init();
            if (rc != 0) {
                uint32_t err = (uint32_t)(-rc);
                send_resp(seq, 1, (const uint8_t *)&err, 4);
            } else {
                uint32_t info[2] = { g_sd_hc, g_sd_ocr };
                send_resp(seq, 0, (const uint8_t *)info, 8);
            }
        } else if (cmd == 0x11u) {
            if ((len & 511u) != 0u || len == 0u) {
                send_resp(seq, 1, 0, 0);
            } else if (sd_write_multi(addr, pkt_buf, len >> 9, 0) != 0) {
                send_resp(seq, 2, 0, 0);
            } else {
                send_resp(seq, 0, 0, 0);
            }
        } else if (cmd == 0x12u) {
            uint32_t cur_lba = addr;
            uint32_t rem     = len;
            int err = 0;
            while (rem > 0u) {
                uint32_t chunk = (rem > 64u) ? 64u : rem;
                if (sd_write_multi(cur_lba, 0, chunk, 1) != 0) { err = 1; break; }
                cur_lba += chunk;
                rem     -= chunk;
            }
            send_resp(seq, err ? 3 : 0, 0, 0);
        } else if (cmd == 0x13u) {
            uint32_t crc = 0u;
            if (sd_crc_sectors(addr, len, &crc) != 0) {
                send_resp(seq, 4, 0, 0);
            } else {
                send_resp(seq, 0, (const uint8_t *)&crc, 4);
            }
        } else {
            send_resp(seq, 3, 0, 0);
        }
    }
}
