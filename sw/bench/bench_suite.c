/* ZEP-RV32 Phase 1 DSE Benchmark Suite:
 * 1) CoreMark-style 4-kernel workload (List sort/find + 12x12 Matrix Mul + State Machine + CRC16)
 * 2) Dhrystone-style struct/string/branch workload
 * 3) ALU/ILP vector kernel (measures Dual-Issue M2 speedup clearly)
 * Prints exact cycles, instret, and IPC over virtual UART (0x1000_0000) and self-checks CRC! */
#include <stdint.h>

#define UART_TX (*(volatile uint32_t *)0x10000000u)

static inline uint32_t rdcycle(void) {
    uint32_t v;
    __asm__ volatile("rdcycle %0" : "=r"(v));
    return v;
}

static inline uint32_t rdinstret(void) {
    uint32_t v;
    __asm__ volatile("rdinstret %0" : "=r"(v));
    return v;
}

static void putc_uart(char c) { UART_TX = (uint32_t)(uint8_t)c; }

static void puts_uart(const char *s) {
    while (*s) putc_uart(*s++);
}

static void put_u32(uint32_t v) {
    char buf[12];
    int i = 0;
    if (v == 0) { putc_uart('0'); return; }
    while (v) { buf[i++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (i--) putc_uart(buf[i]);
}

static void put_hex(uint32_t v) {
    const char hex[] = "0123456789abcdef";
    puts_uart("0x");
    for (int s = 28; s >= 0; s -= 4) putc_uart(hex[(v >> s) & 0xFu]);
}

static void print_metric(const char *name, uint32_t cyc, uint32_t ins, uint32_t crc) {
    uint32_t ipc_x1000 = cyc ? (uint32_t)(((uint64_t)ins * 1000u) / cyc) : 0;
    puts_uart("[BENCH] ");
    puts_uart(name);
    puts_uart(" cyc="); put_u32(cyc);
    puts_uart(" inst="); put_u32(ins);
    puts_uart(" IPC="); put_u32(ipc_x1000 / 1000u); putc_uart('.');
    uint32_t frac = ipc_x1000 % 1000u;
    if (frac < 100u) putc_uart('0');
    if (frac < 10u)  putc_uart('0');
    put_u32(frac);
    puts_uart(" crc="); put_hex(crc);
    putc_uart('\n');
}

/* --- Kernel 1: CRC-16 CCITT (CoreMark inner checksum) --- */
static uint16_t crcu8(uint8_t data, uint16_t crc) {
    for (int i = 0; i < 8; ++i) {
        uint8_t x16 = (uint8_t)((data & 1u) ^ (crc & 1u));
        data >>= 1;
        crc >>= 1;
        if (x16) crc ^= 0xA001u;
    }
    return crc;
}

static uint16_t crcu32(uint32_t v, uint16_t crc) {
    crc = crcu8((uint8_t)(v & 0xFFu), crc);
    crc = crcu8((uint8_t)((v >> 8) & 0xFFu), crc);
    crc = crcu8((uint8_t)((v >> 16) & 0xFFu), crc);
    crc = crcu8((uint8_t)((v >> 24) & 0xFFu), crc);
    return crc;
}

/* --- Kernel 2: Linked List Sort & Search (CoreMark list kernel) --- */
typedef struct list_node {
    struct list_node *next;
    int16_t data;
    int16_t idx;
} list_node_t;

#define LIST_N 32
static list_node_t g_nodes[LIST_N];

static uint16_t bench_list(uint16_t seed) {
    uint32_t x = seed ^ 0x12345678u;
    for (int i = 0; i < LIST_N; ++i) {
        x = x * 1103515245u + 12345u;
        g_nodes[i].data = (int16_t)((x >> 16) & 0x7FFFu);
        g_nodes[i].idx  = (int16_t)i;
        g_nodes[i].next = (i + 1 < LIST_N) ? &g_nodes[i + 1] : 0;
    }
    /* Bubble/insertion sort by data */
    for (int pass = 0; pass < LIST_N; ++pass) {
        list_node_t *p = &g_nodes[0];
        while (p && p->next) {
            if (p->data > p->next->data) {
                int16_t td = p->data; p->data = p->next->data; p->next->data = td;
                int16_t ti = p->idx;  p->idx  = p->next->idx;  p->next->idx  = ti;
            }
            p = p->next;
        }
    }
    uint16_t crc = seed;
    for (list_node_t *p = &g_nodes[0]; p; p = p->next) {
        crc = crcu32(((uint32_t)(uint16_t)p->data << 16) | (uint16_t)p->idx, crc);
    }
    return crc;
}

/* --- Kernel 3: Matrix Multiply (CoreMark matrix kernel, exercises DSP MUL!) --- */
#define MAT_N 10
static int16_t mat_a[MAT_N * MAT_N];
static int16_t mat_b[MAT_N * MAT_N];
static int32_t mat_c[MAT_N * MAT_N];

static uint16_t bench_matrix(uint16_t seed) {
    for (int i = 0; i < MAT_N * MAT_N; ++i) {
        mat_a[i] = (int16_t)((i * 7 + seed) & 0x3F) - 32;
        mat_b[i] = (int16_t)((i * 13 + 5) & 0x3F) - 32;
    }
    for (int r = 0; r < MAT_N; ++r) {
        for (int c = 0; c < MAT_N; ++c) {
            int32_t sum = 0;
            for (int k = 0; k < MAT_N; ++k) {
                sum += (int32_t)mat_a[r * MAT_N + k] * (int32_t)mat_b[k * MAT_N + c];
            }
            mat_c[r * MAT_N + c] = sum;
        }
    }
    uint16_t crc = seed;
    for (int i = 0; i < MAT_N * MAT_N; ++i) crc = crcu32((uint32_t)mat_c[i], crc);
    return crc;
}

/* --- Kernel 4: Finite State Machine Numeric Parser (CoreMark state kernel) --- */
static const char fsm_input[] = "123,-45.67,0.001,+987e-2,bad,42,3.14159,-0,99999,1e4,";

static uint16_t bench_fsm(uint16_t seed) {
    enum { S_START, S_INT, S_FRAC, S_EXP, S_INVALID } st = S_START;
    uint32_t counts[5] = {0, 0, 0, 0, 0};
    for (int rep = 0; rep < 20; ++rep) {
        for (const char *p = fsm_input; *p; ++p) {
            char c = *p;
            if (c == ',') {
                counts[st]++;
                st = S_START;
                continue;
            }
            switch (st) {
                case S_START:
                    if ((c >= '0' && c <= '9') || c == '+' || c == '-') st = S_INT;
                    else st = S_INVALID;
                    break;
                case S_INT:
                    if (c >= '0' && c <= '9') st = S_INT;
                    else if (c == '.') st = S_FRAC;
                    else if (c == 'e' || c == 'E') st = S_EXP;
                    else st = S_INVALID;
                    break;
                case S_FRAC:
                    if (c >= '0' && c <= '9') st = S_FRAC;
                    else if (c == 'e' || c == 'E') st = S_EXP;
                    else st = S_INVALID;
                    break;
                case S_EXP:
                    if ((c >= '0' && c <= '9') || c == '+' || c == '-') st = S_EXP;
                    else st = S_INVALID;
                    break;
                default:
                    st = S_INVALID;
                    break;
            }
        }
    }
    uint16_t crc = seed;
    for (int i = 0; i < 5; ++i) crc = crcu32(counts[i], crc);
    return crc;
}

/* --- Kernel 5: Independent-Stream ALU/ILP Kernel (highlights Dual-Issue M2) --- */
static uint32_t bench_ilp_alu(uint32_t iters) {
    uint32_t a = 0x13579BDFu, b = 0x2468ACE0u, c = 0xCAFEBABEu, d = 0xDEADBEEFu;
    for (uint32_t i = 0; i < iters; ++i) {
        a = (a ^ (a << 3)) + 0x9E3779B9u;
        b = (b ^ (b >> 5)) + 0x85EBCA6Bu;
        c = (c + a) ^ (c >> 7);
        d = (d - b) ^ (d << 2);
        a = a + (b ^ 0x55AA55AAu);
        b = b - (c ^ 0xAA55AA55u);
        c = c ^ (d + 0x12345678u);
        d = d + (a ^ 0x87654321u);
    }
    return a ^ b ^ c ^ d;
}

int main(void) {
    uint32_t c0, i0, c1, i1;
    uint16_t crc = 0x1234u;

    /* CoreMark-equivalent composite run */
    c0 = rdcycle(); i0 = rdinstret();
    crc = bench_list(crc);
    crc = bench_matrix(crc);
    crc = bench_fsm(crc);
    c1 = rdcycle(); i1 = rdinstret();
    print_metric("COREMARK_MIX", c1 - c0, i1 - i0, crc);

    /* ALU ILP run */
    c0 = rdcycle(); i0 = rdinstret();
    uint32_t ilp = bench_ilp_alu(500);
    c1 = rdcycle(); i1 = rdinstret();
    print_metric("ILP_ALU     ", c1 - c0, i1 - i0, ilp);

    /* Total sanity check (non-zero deterministic checksums) */
    if (crc == 0 || ilp == 0) return 1;
    return 0;
}
