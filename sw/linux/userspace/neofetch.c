/* ZEP-RV32 Ultra-Compact Native Neofetch (~6 KB static RV32IMAC + musl!)
 * Zero stdio bloat, zero bash dependency; reads live /proc & uname().
 * Usage: neofetch [--ips]
 */
#include <fcntl.h>
#include <string.h>
#include <sys/utsname.h>
#include <unistd.h>

#define C_RST  "\033[0m"
#define C_CYN  "\033[1;36m"
#define C_BLU  "\033[1;34m"
#define C_YLW  "\033[1;33m"
#define C_GRN  "\033[1;32m"
#define C_WHT  "\033[1;37m"

static char out_buf[4096];
static int  out_pos;

static void out_s(const char *s) {
    while (*s && out_pos < (int)sizeof(out_buf) - 1)
        out_buf[out_pos++] = *s++;
}

static void out_u(unsigned long v) {
    char tmp[24];
    int n = 0;
    if (v == 0) tmp[n++] = '0';
    else while (v > 0) { tmp[n++] = (char)('0' + (v % 10ul)); v /= 10ul; }
    while (n > 0 && out_pos < (int)sizeof(out_buf) - 1)
        out_buf[out_pos++] = tmp[--n];
}

static void flush_out(void) {
    if (out_pos > 0) {
        (void)write(1, out_buf, (size_t)out_pos);
        out_pos = 0;
    }
}

static int read_file_buf(const char *path, char *buf, int max_len) {
    int fd = open(path, O_RDONLY);
    if (fd < 0) { buf[0] = '\0'; return -1; }
    int n = (int)read(fd, buf, (size_t)(max_len - 1));
    close(fd);
    if (n < 0) n = 0;
    buf[n] = '\0';
    return n;
}

static unsigned long parse_ul(const char *p) {
    while (*p == ' ' || *p == '\t') p++;
    unsigned long v = 0;
    while (*p >= '0' && *p <= '9') { v = v * 10ul + (unsigned long)(*p - '0'); p++; }
    return v;
}

static unsigned long find_mem_field(const char *buf, const char *key) {
    size_t kl = strlen(key);
    const char *p = buf;
    while (*p) {
        if (strncmp(p, key, kl) == 0) return parse_ul(p + kl);
        while (*p && *p != '\n') p++;
        if (*p == '\n') p++;
    }
    return 0;
}

int main(int argc, char **argv) {
    int ips_mode = (argc > 1 && strcmp(argv[1], "--ips") == 0);

    struct utsname u;
    memset(&u, 0, sizeof(u));
    if (uname(&u) != 0) {
        strcpy(u.nodename, "zeprv32");
        strcpy(u.release, "6.6.75");
        strcpy(u.machine, "riscv32");
    }

    char fbuf[1024];
    read_file_buf("/proc/meminfo", fbuf, sizeof(fbuf));
    unsigned long tot_kb   = find_mem_field(fbuf, "MemTotal:");
    unsigned long avail_kb = find_mem_field(fbuf, "MemAvailable:");
    if (avail_kb == 0) {
        avail_kb = find_mem_field(fbuf, "MemFree:") +
                   find_mem_field(fbuf, "Buffers:") +
                   find_mem_field(fbuf, "Cached:");
    }
    unsigned long used_kb = (tot_kb > avail_kb) ? (tot_kb - avail_kb) : 0;
    unsigned long pct     = (tot_kb > 0) ? (used_kb * 100ul / tot_kb) : 0;

    read_file_buf("/proc/uptime", fbuf, sizeof(fbuf));
    unsigned long up_sec = parse_ul(fbuf);
    unsigned long hrs = up_sec / 3600ul;
    unsigned long mins = (up_sec % 3600ul) / 60ul;
    unsigned long secs = up_sec % 60ul;

    char load_s[48];
    read_file_buf("/proc/loadavg", fbuf, sizeof(fbuf));
    int li = 0, spaces = 0;
    for (int i = 0; fbuf[i] && li < 40; i++) {
        if (fbuf[i] == ' ') {
            if (++spaces >= 3) break;
            load_s[li++] = ','; load_s[li++] = ' ';
        } else {
            load_s[li++] = fbuf[i];
        }
    }
    load_s[li] = '\0';

    if (ips_mode) {
        out_s("\n" C_CYN "root@"); out_s(u.nodename); out_s(C_RST "\n");
        out_s(C_BLU "----------------------" C_RST "\n");
        out_s(C_YLW "OS:  " C_RST "Linux "); out_s(u.release); out_s(" "); out_s(u.machine); out_s("\n");
        out_s(C_YLW "CPU: " C_RST "ZEP-RV32 Sv32 36MHz\n");
        out_s(C_YLW "SOC: " C_RST "GW1NR-9C 8399 LUT4\n");
        out_s(C_YLW "MEM: " C_RST); out_u(used_kb); out_s("/"); out_u(tot_kb); out_s("K ("); out_u(pct); out_s("%)\n");
        out_s(C_YLW "UP:  " C_RST);
        if (hrs) { out_u(hrs); out_s("h "); }
        if (mins || hrs) { out_u(mins); out_s("m "); }
        out_u(secs); out_s("s\n");
        out_s(C_YLW "FB:  " C_RST "IPS 240x135 + HDMI\n\n");
        flush_out();
        return 0;
    }

    static const char *const logo[14] = {
        C_CYN "       _____ ______ ____  " C_RST,
        C_CYN "      /__  // ____// __ \\ " C_RST,
        C_CYN "        / // __/  / /_/ / " C_RST,
        C_BLU "       / // /___ / ____/  " C_RST,
        C_BLU "      /____/_____/_/      " C_RST,
        C_YLW "          .---.           " C_RST,
        C_YLW "         / o o \\   " C_WHT "RV32" C_YLW "   " C_RST,
        C_YLW "         \\  >  /   " C_GRN "XIP!" C_YLW "   " C_RST,
        C_WHT "        /`-----'\\         " C_RST,
        C_WHT "       /  |   |  \\        " C_RST,
        C_YLW "      (___|___|___)       " C_RST,
        C_BLU "     GW1NR-9C  8.6K LUT   " C_RST,
        "                          ",
        "                          "
    };

    out_s("\n");
    for (int i = 0; i < 14; i++) {
        out_s("  "); out_s(logo[i]); out_s("  ");
        switch (i) {
        case 0:
            out_s(C_CYN "root" C_RST "@" C_CYN); out_s(u.nodename); out_s(C_RST); break;
        case 1:
            out_s(C_BLU "------------------------------" C_RST); break;
        case 2:
            out_s(C_CYN "OS" C_RST ": ZEP-RV32 Linux "); out_s(u.release); out_s(" (musl + BusyBox)"); break;
        case 3:
            out_s(C_CYN "Host" C_RST ": Sipeed Tang Nano 9K (GW1NR-LV9QN88PC6/I5)"); break;
        case 4:
            out_s(C_CYN "Kernel" C_RST ": "); out_s(u.release); out_s(" "); out_s(u.machine); out_s(" (Flash XIP)"); break;
        case 5:
            out_s(C_CYN "Uptime" C_RST ": ");
            if (hrs) { out_u(hrs); out_s(" hours, "); }
            if (mins || hrs) { out_u(mins); out_s(" mins, "); }
            out_u(secs); out_s(" secs"); break;
        case 6:
            out_s(C_CYN "Shell" C_RST ": BusyBox v1.36.1 ash (BL702 UART0)"); break;
        case 7:
            out_s(C_CYN "CPU" C_RST ": ZEP-RV32 RV32IMAC + Sv32 MMU @ 36 MHz"); break;
        case 8:
            out_s(C_CYN "FPGA" C_RST ": 8,399/8,640 LUT4 (97.2%) | 22/26 BSRAM"); break;
        case 9:
            out_s(C_CYN "Bus" C_RST ": AMBA AXI4 (3x5) + AMBA APB3 (12 Slaves)"); break;
        case 10:
            out_s(C_CYN "Display" C_RST ": fb0 ST7789 240x135 | fb1 HDMI 640x480@60"); break;
        case 11:
            out_s(C_CYN "Memory" C_RST ": "); out_u(used_kb); out_s(" KiB / "); out_u(tot_kb);
            out_s(" KiB ("); out_u(pct); out_s("%) | Load: "); out_s(load_s); break;
        case 12:
            out_s("\033[40m   \033[41m   \033[42m   \033[43m   \033[44m   \033[45m   \033[46m   \033[47m   " C_RST); break;
        case 13:
            out_s("\033[100m   \033[101m   \033[102m   \033[103m   \033[104m   \033[105m   \033[106m   \033[107m   " C_RST); break;
        }
        out_s("\n");
    }
    out_s("\n");
    flush_out();
    return 0;
}
