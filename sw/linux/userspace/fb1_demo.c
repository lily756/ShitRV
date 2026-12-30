/* ZEP-RV32 Dual-Display Demo for Secondary Display (/dev/fb1, auto-sized via ioctl)
 * Default mapping: /dev/fb0 = 1.14" ST7789 IPS (240x135 fbcon Shell)
 *                  /dev/fb1 = HDMI (320x240 -> 640x480@60 RGB565 Live Dashboard)
 * Zero external dependencies — compiles cleanly with musl libc!
 */
#include <fcntl.h>
#include <linux/fb.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

static int fb_w = 320;
static int fb_h = 240;

#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | ((b) >> 3)))

/* Compact 5x7 uppercase/digit/symbol bitmap font (ASCII 32..95) */
static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"' */
    {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */
    {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */
    {0x00,0x05,0x03,0x00,0x00}, /* ''' */
    {0x00,0x1C,0x22,0x41,0x00}, /* '(' */
    {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x14,0x08,0x3E,0x08,0x14}, /* '*' */
    {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */
    {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */
    {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */
    {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* '<' */
    {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */
    {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
    {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
    {0x00,0x7F,0x41,0x41,0x00}, /* '[' */
    {0x02,0x04,0x08,0x10,0x20}, /* '\' */
    {0x00,0x41,0x41,0x7F,0x00}, /* ']' */
    {0x04,0x02,0x01,0x02,0x04}, /* '^' */
    {0x40,0x40,0x40,0x40,0x40}, /* '_' */
};

static void fill_rect(uint16_t *fb, int x0, int y0, int w, int h, uint16_t c) {
    for (int y = y0; y < y0 + h && y < fb_h; y++) {
        if (y < 0) continue;
        uint16_t *row = fb + y * fb_w;
        for (int x = x0; x < x0 + w && x < fb_w; x++) {
            if (x >= 0) row[x] = c;
        }
    }
}

static void draw_char(uint16_t *fb, int x, int y, char ch, uint16_t fg, uint16_t bg, int scale) {
    if (ch >= 'a' && ch <= 'z') ch -= 32;
    if (ch < 32 || ch > 95) ch = '?';
    const uint8_t *g = font5x7[ch - 32];
    for (int col = 0; col < 5; col++) {
        uint8_t bits = g[col];
        for (int row = 0; row < 7; row++) {
            uint16_t c = (bits & (1u << row)) ? fg : bg;
            fill_rect(fb, x + col * scale, y + row * scale, scale, scale, c);
        }
    }
    fill_rect(fb, x + 5 * scale, y, scale, 7 * scale, bg);
}

static void draw_str(uint16_t *fb, int x, int y, const char *s, uint16_t fg, uint16_t bg, int scale) {
    while (*s) {
        draw_char(fb, x, y, *s++, fg, bg, scale);
        x += 6 * scale;
    }
}

static void read_meminfo(unsigned long *total_kb, unsigned long *free_kb) {
    *total_kb = 0;
    *free_kb = 0;
    FILE *f = fopen("/proc/meminfo", "r");
    if (!f) return;
    char line[128];
    while (fgets(line, sizeof(line), f)) {
        if (strncmp(line, "MemTotal:", 9) == 0)
            sscanf(line + 9, "%lu", total_kb);
        else if (strncmp(line, "MemFree:", 8) == 0)
            sscanf(line + 8, "%lu", free_kb);
    }
    fclose(f);
}

int main(int argc, char **argv) {
    int once = (argc > 1 && strcmp(argv[1], "--once") == 0);
    int fd = open("/dev/fb1", O_RDWR);
    if (fd < 0) {
        perror("open /dev/fb1");
        return 1;
    }
    struct fb_var_screeninfo vinfo;
    if (ioctl(fd, FBIOGET_VSCREENINFO, &vinfo) == 0 && vinfo.xres > 0 && vinfo.yres > 0) {
        fb_w = (int)vinfo.xres;
        fb_h = (int)vinfo.yres;
    }
    size_t fb_bytes = (size_t)fb_w * (size_t)fb_h * 2u;
    uint16_t *fb = mmap(NULL, fb_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (fb == MAP_FAILED) {
        perror("mmap /dev/fb1");
        close(fd);
        return 1;
    }

    uint16_t bg   = RGB565(8, 16, 40);
    uint16_t hdr  = RGB565(0, 140, 220);
    uint16_t wht  = RGB565(255, 255, 255);
    uint16_t grn  = RGB565(80, 255, 120);
    uint16_t ylw  = RGB565(255, 230, 60);
    uint16_t cyn  = RGB565(80, 230, 255);
    uint16_t brd  = RGB565(40, 180, 255);

    int hdr_h = (fb_h >= 200) ? 34 : 24;
    fill_rect(fb, 0, 0, fb_w, fb_h, bg);
    fill_rect(fb, 0, 0, fb_w, hdr_h, hdr);
    fill_rect(fb, 0, 0, fb_w, 2, brd);
    fill_rect(fb, 0, fb_h - 2, fb_w, 2, brd);
    fill_rect(fb, 0, 0, 2, fb_h, brd);
    fill_rect(fb, fb_w - 2, 0, 2, fb_h, brd);

    int pad_x = (fb_w >= 300) ? 16 : 10;
    int y_base = (fb_h >= 200) ? 48 : 32;
    int y_step = (fb_h >= 200) ? 20 : 12;
    int sc = (fb_w >= 300) ? 2 : 1;

    draw_str(fb, pad_x, (hdr_h - 14) / 2, "ZEP-RV32 LINUX 6.6", wht, hdr, 2);

    draw_str(fb, pad_x, y_base + 0 * y_step, "CPU: RV32IMAC SV32 36MHZ", cyn, bg, 1);
    draw_str(fb, pad_x, y_base + 1 * y_step, "BUS: AMBA AXI4 + APB3", cyn, bg, 1);
    draw_str(fb, pad_x, y_base + 2 * y_step, "FB0: IPS  240X135 SHELL", grn, bg, 1);
    draw_str(fb, pad_x, y_base + 3 * y_step, "FB1: HDMI 640X480 LIVE", ylw, bg, 1);

    /* RGB gradient bar at bottom */
    int bar_h = (fb_h >= 200) ? 24 : 14;
    int bar_y = fb_h - bar_h - 10;
    for (int x = pad_x; x < fb_w - pad_x; x++) {
        int p = (x - pad_x) * 255 / (fb_w - 2 * pad_x);
        uint16_t c = RGB565(p, 255 - p, (p * 2) & 0xFF);
        fill_rect(fb, x, bar_y, 1, bar_h, c);
    }

    int tick = 0;
    int y_ram  = y_base + 4 * y_step + 6;
    int y_stat = y_ram + (sc == 2 ? 22 : 14);
    for (;;) {
        unsigned long tot = 0, fre = 0;
        read_meminfo(&tot, &fre);
        char buf[48];
        snprintf(buf, sizeof(buf), "RAM:%luKB FREE:%luKB  ", tot, fre);
        draw_str(fb, pad_x, y_ram, buf, wht, bg, 1);
        snprintf(buf, sizeof(buf), "XIP FLASH + MUSL OK #%d  ", tick++);
        draw_str(fb, pad_x, y_stat, buf, grn, bg, 1);
        if (once) break;
        sleep(1);
    }
    return 0;
}
