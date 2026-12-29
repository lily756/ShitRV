/* Minimal RV32IMAC toolchain sanity test for Phase 0 Exit Gate */
#include <stdint.h>

volatile uint32_t g_result;

static uint32_t mul_add_c(uint32_t a, uint32_t b, uint32_t c) {
    return (a * b) + c;
}

void _start(void) {
    uint32_t acc = 0;
    for (uint32_t i = 1; i <= 10; ++i) {
        acc = mul_add_c(acc, 3u, i);
    }
    g_result = acc;
    for (;;) {
        __asm__ volatile("wfi");
    }
}
