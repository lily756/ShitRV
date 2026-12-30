/* ZEP-RV32 Native lscpu (~6 KB static RV32IMAC + musl!)
 * Reads live /proc/cpuinfo, /proc/meminfo, and uname() and prints util-linux style lscpu output.
 */
#include <fcntl.h>
#include <string.h>
#include <sys/utsname.h>
#include <unistd.h>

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

static void find_kv(const char *buf, const char *key, char *dst, int dst_sz) {
    size_t kl = strlen(key);
    const char *p = buf;
    dst[0] = '\0';
    while (*p) {
        if (strncmp(p, key, kl) == 0) {
            const char *q = p + kl;
            while (*q && *q != ':' && *q != '\n') q++;
            if (*q == ':') q++;
            while (*q == ' ' || *q == '\t') q++;
            int i = 0;
            while (*q && *q != '\n' && *q != '\r' && i < dst_sz - 1)
                dst[i++] = *q++;
            dst[i] = '\0';
            return;
        }
        while (*p && *p != '\n') p++;
        if (*p == '\n') p++;
    }
}

static unsigned long parse_ul(const char *p) {
    while (*p == ' ' || *p == '\t') p++;
    unsigned long v = 0;
    while (*p >= '0' && *p <= '9') { v = v * 10ul + (unsigned long)(*p - '0'); p++; }
    return v;
}

static void row(const char *k, const char *v) {
    out_s(k);
    int len = (int)strlen(k);
    for (int i = len; i < 24; i++) out_s(" ");
    out_s(v);
    out_s("\n");
}

int main(void) {
    struct utsname u;
    memset(&u, 0, sizeof(u));
    if (uname(&u) != 0) strcpy(u.machine, "riscv32");

    char cpuinfo[1024], meminfo[1024];
    read_file_buf("/proc/cpuinfo", cpuinfo, sizeof(cpuinfo));
    read_file_buf("/proc/meminfo", meminfo, sizeof(meminfo));

    char isa[128], mmu[64], uarch[64], mem_s[64];
    find_kv(cpuinfo, "isa",   isa,   sizeof(isa));
    find_kv(cpuinfo, "mmu",   mmu,   sizeof(mmu));
    find_kv(cpuinfo, "uarch", uarch, sizeof(uarch));
    find_kv(meminfo, "MemTotal", mem_s, sizeof(mem_s));
    unsigned long mem_kb = parse_ul(mem_s);

    if (!isa[0]) strcpy(isa, "rv32imac_zicsr_zifencei");
    if (!mmu[0]) strcpy(mmu, "sv32");

    row("Architecture:",      u.machine);
    row("CPU op-mode(s):",    "32-bit");
    row("Address sizes:",     "32 bits physical, 32 bits virtual (Sv32)");
    row("Byte Order:",        "Little Endian");
    row("CPU(s):",            "1");
    row("On-line CPU(s) list:", "0");
    row("Vendor ID:",         "ZEP-RV32 (Custom FPGA Soft-Core)");
    row("Model name:",        "zeprv_core RV32IMAC + Sv32 MMU");
    row("Thread(s) per core:", "1");
    row("Core(s) per socket:", "1");
    row("Socket(s):",         "1");
    row("CPU max MHz:",       "36.0000");
    row("CPU min MHz:",       "36.0000");
    row("ISA:",               isa);
    row("MMU:",               mmu);
    if (uarch[0]) row("Microarchitecture:", uarch);
    row("L1d cache:",         "4 KiB (1 instance, Write-Through, 32B line)");
    row("L1i cache:",         "4 KiB (1 instance, VIPT, 32B line)");
    row("FPGA Device:",       "Gowin GW1NR-LV9QN88PC6/I5 (Tang Nano 9K)");
    row("FPGA Utilization:",  "8,399 / 8,640 LUT4 (97.2%) | 22 / 26 BSRAM");
    row("Interconnect:",      "AMBA AXI4 (3x5 Crossbar) + AMBA APB3 (12 Slaves)");
    out_s("System Memory:          ");
    if (mem_kb > 0) { out_u(mem_kb); out_s(" KiB usable ("); out_u((mem_kb + 2048ul) / 1024ul); out_s(" MB physical PSRAM)\n"); }
    else { out_s("8 MB SiP PSRAM\n"); }
    row("Flash XIP:",         "4 MB P25Q32H (0x3B Dual-Output @ 18 MHz)");

    flush_out();
    return 0;
}
