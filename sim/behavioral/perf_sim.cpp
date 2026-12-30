// ZEP-RV32 Stage 1 Cycle-Accurate Behavioral Microarchitecture Simulator
// Reads 24-byte binary instruction traces exported by Verilator (`tb_core`/`tb_soc`)
// and sweeps clock ratios (2:1 / 4:1), I$/D$ geometry, WB+WA, 0xBB CRM XIP + 64B prefetch,
// Sv32 TLB sizes, BTB, DSP Mul/Shifter, and Display AXI/PSRAM contention at ~50M inst/s!
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

struct __attribute__((packed)) TraceRec {
    uint32_t pc;
    uint32_t pa_pc;
    uint32_t mem_va;
    uint32_t mem_pa;
    uint16_t flags;
    uint8_t  rd;
    uint8_t  rs1;
    uint8_t  rs2;
    uint8_t  shamt;
    uint8_t  priv;
    uint8_t  satp_en;
};

enum Flags : uint16_t {
    FL_RVC     = 1u << 0,
    FL_LOAD    = 1u << 1,
    FL_STORE   = 1u << 2,
    FL_AMO     = 1u << 3,
    FL_BRANCH  = 1u << 4,
    FL_JAL     = 1u << 5,
    FL_JALR    = 1u << 6,
    FL_TAKEN   = 1u << 7,
    FL_MUL     = 1u << 8,
    FL_DIV     = 1u << 9,
    FL_SHIFT   = 1u << 10,
    FL_FENCE_I = 1u << 11,
    FL_SFENCE  = 1u << 12,
    FL_CSR     = 1u << 13,
    FL_XRET    = 1u << 14,
    FL_RD_WE   = 1u << 15,
};

struct Config {
    std::string name;
    double sys_mhz         = 36.0;
    double psram_ratio     = 2.0;   // memory_clk / sys_clk (2.0 or 4.0)
    int    ic_kb           = 4;     // 4, 8, 12, 16
    int    ic_ways         = 1;     // 1, 2, 3, 4
    int    dc_kb           = 4;     // 4, 8
    int    dc_ways         = 1;     // 1, 2
    bool   dc_wb           = false; // Write-Back + Write-Allocate (FB window stays WT!)
    int    dc_hit_stall    = 2;     // Extra stall cycles on D$ hit (2 = baseline 3c; 0 = pipelined 1c!)
    int    itlb_entries    = 1;     // 1, 4, 8
    int    dtlb_entries    = 1;     // 1, 4, 8
    int    btb_entries     = 0;     // 0 or 128
    bool   dsp_mul         = false; // false = ~34c iterative, true = 2c DSP (+1 stall)
    bool   dsp_shift       = false; // false = shamt+1 cycles, true = 1c DSP (+0 stall)
    int    xip_miss_cyc    = 344;   // 32B random Flash XIP refill cycles in sys_clk
    int    xip_stream_cyc  = 0;     // If >0: 64B stream prefetch enabled; cost of streaming 2nd 32B line
    int    psram_rd_cyc    = 24;    // 32B PSRAM read burst in sys_clk
    int    psram_wr32_cyc  = 15;    // 32B PSRAM write burst in sys_clk
    int    psram_wr4_cyc   = 10;    // 4B WT PSRAM write in sys_clk
    int    psram_tcmd_cyc  = 14;    // IPUG943 Tcmd cooldown in sys_clk (14 in 2:1, 7 in 4:1)
    int    mmio_cyc        = 6;     // APB3 MMIO read/write cycles
    bool   hdmi_on         = true;  // 640x480@60 (9.216 MB/s) PSRAM contention
    bool   ips_continuous  = true;  // true = 46fps continuous, false = ips_dirty (0% idle!)
};

struct CacheLine {
    bool     valid = false;
    bool     dirty = false;
    uint32_t tag   = 0;
    uint32_t lru   = 0;
};

struct SetAssocCache {
    int sets = 1, ways = 1;
    std::vector<CacheLine> lines;
    uint32_t tick = 0;

    void init(int size_kb, int w) {
        ways = w;
        sets = (size_kb * 1024) / (32 * ways);
        lines.assign((size_t)sets * ways, CacheLine{});
        tick = 0;
    }

    void invalidate_all() {
        for (auto& l : lines) { l.valid = false; l.dirty = false; }
    }

    int count_and_clean_dirty() {
        int d = 0;
        for (auto& l : lines) {
            if (l.valid && l.dirty) { l.dirty = false; d++; }
        }
        return d;
    }

    // Returns: 0 = hit, 1 = clean miss, 2 = dirty eviction + miss
    int access(uint32_t pa, bool is_write, bool wb_mode) {
        tick++;
        uint32_t line_idx = pa >> 5;
        uint32_t set_idx  = line_idx % (uint32_t)sets;
        uint32_t tag      = line_idx / (uint32_t)sets;
        size_t base = (size_t)set_idx * ways;

        for (int w = 0; w < ways; w++) {
            auto& l = lines[base + w];
            if (l.valid && l.tag == tag) {
                l.lru = tick;
                if (is_write && wb_mode) l.dirty = true;
                return 0; // HIT
            }
        }
        // Miss: if WT write, no write-allocate
        if (is_write && !wb_mode) return 1;

        // Choose victim (invalid first, else LRU)
        int vic = 0;
        uint32_t best_lru = UINT32_MAX;
        for (int w = 0; w < ways; w++) {
            auto& l = lines[base + w];
            if (!l.valid) { vic = w; break; }
            if (l.lru < best_lru) { best_lru = l.lru; vic = w; }
        }
        bool was_dirty = lines[base + vic].valid && lines[base + vic].dirty;
        lines[base + vic].valid = true;
        lines[base + vic].dirty = (is_write && wb_mode);
        lines[base + vic].tag   = tag;
        lines[base + vic].lru   = tick;
        return was_dirty ? 2 : 1;
    }
};

struct FullAssocTLB {
    int n = 1;
    std::vector<uint32_t> vpn;
    std::vector<bool>     valid;
    std::vector<bool>     superpage;
    int rr = 0;

    void init(int entries) {
        n = entries;
        vpn.assign(n, 0);
        valid.assign(n, false);
        superpage.assign(n, false);
        rr = 0;
    }
    void flush() {
        std::fill(valid.begin(), valid.end(), false);
        rr = 0;
    }
    // Linux RV32 Sv32 maps kernel linear RAM (0xC000_0000..0xC07F_FFFF) and XIP Flash
    // (0xBF00_0000..0xBFFF_FFFF or pa in 0x2000_0000..0x203F_FFFF) with 4 MB superpages!
    bool lookup_and_fill(uint32_t va, uint32_t pa, bool& was_super) {
        uint32_t v = va >> 12;
        for (int i = 0; i < n; i++) {
            if (!valid[i]) continue;
            if (superpage[i]) {
                if ((vpn[i] >> 10) == (v >> 10)) { was_super = true; return true; }
            } else {
                if (vpn[i] == v) { was_super = false; return true; }
            }
        }
        // Only kernel linear RAM (0xC000_0000..0xC07F_FFFF) uses 4 MB superpages;
        // XIP kernel .text/.rodata (0xBE00_0000) & vmalloc/fixmap/user use 4 KB pages!
        bool is_sup = (va >= 0xC0000000u && va < 0xC0800000u);
        was_super     = is_sup;
        vpn[rr]       = v;
        valid[rr]     = true;
        superpage[rr] = is_sup;
        rr = (rr + 1) % n;
        return false;
    }
};

struct BTBEntry {
    bool     valid  = false;
    uint32_t tag    = 0;
    uint32_t target = 0;
    uint8_t  ctr    = 1; // 2-bit saturating: 0,1=NT, 2,3=T
};

struct Stats {
    uint64_t inst = 0;
    uint64_t cyc_retire = 0;
    uint64_t cyc_ic_xip = 0;
    uint64_t cyc_ic_ram = 0;
    uint64_t cyc_dc_wt  = 0;
    uint64_t cyc_dc_miss = 0;
    uint64_t cyc_dc_hit_oh = 0;
    uint64_t cyc_tlb_ptw = 0;
    uint64_t cyc_fence_i = 0;
    uint64_t cyc_muldiv = 0;
    uint64_t cyc_shift  = 0;
    uint64_t cyc_csr    = 0;
    uint64_t cyc_load_use = 0;
    uint64_t cyc_br_flush = 0;
    uint64_t cyc_disp_blk = 0;
    uint64_t ic_hits = 0, ic_misses = 0, ic_pref_hits = 0;
    uint64_t dc_hits = 0, dc_misses = 0, dc_evicts = 0;
    uint64_t itlb_misses = 0, dtlb_misses = 0;
    uint64_t br_total = 0, br_mispred = 0;
};

static inline bool is_flash_pa(uint32_t pa) {
    return (pa >= 0x20000000u && pa < 0x20400000u);
}
static inline bool is_ram_wb_pa(uint32_t pa) {
    // 0x8000_0000..0x8079_FFFF = Main WB RAM; 0x807A_0000..0x807F_FFFF = Dual-FB WT/NC!
    return (pa >= 0x80000000u && pa < 0x807A0000u);
}
static inline bool is_ram_any_pa(uint32_t pa) {
    return (pa >= 0x80000000u && pa < 0x80800000u);
}

Stats run_sim(const std::vector<TraceRec>& tr, const Config& cfg) {
    SetAssocCache ic, dc;
    ic.init(cfg.ic_kb, cfg.ic_ways);
    dc.init(cfg.dc_kb, cfg.dc_ways);
    FullAssocTLB itlb, dtlb;
    itlb.init(cfg.itlb_entries);
    dtlb.init(cfg.dtlb_entries);

    std::vector<BTBEntry> btb;
    if (cfg.btb_entries > 0) btb.assign(cfg.btb_entries, BTBEntry{});

    Stats st;
    uint64_t cyc = 0;
    uint64_t psram_free_cyc = 0;

    // 64B XIP stream prefetch tracker (keeps CS# low after a miss to stream pa_line + 32)
    bool     pref_valid = false;
    uint32_t pref_line_pa = 0;
    uint64_t pref_ready_cyc = 0;

    // Display PSRAM periodic contention model:
    // HDMI: 288,000 bursts/sec -> period in sys_clk cycles, each burst occupies psram_rd_cyc
    // IPS : 93,150 bursts/sec if continuous, else 0
    double hdmi_busy_frac = cfg.hdmi_on
        ? (288000.0 * (double)(cfg.psram_rd_cyc + cfg.psram_tcmd_cyc * 0.4) / (cfg.sys_mhz * 1e6))
        : 0.0;
    double ips_busy_frac = cfg.ips_continuous
        ? (93150.0 * (double)(cfg.psram_rd_cyc + cfg.psram_tcmd_cyc * 0.4) / (cfg.sys_mhz * 1e6))
        : 0.0;
    double disp_busy_frac = std::min(0.45, hdmi_busy_frac + ips_busy_frac);
    // Expected blocking penalty per CPU PSRAM transaction when colliding with an active display burst
    double disp_avg_blk = disp_busy_frac * (0.5 * (double)cfg.psram_rd_cyc + (double)cfg.psram_tcmd_cyc * 0.5);
    double disp_blk_acc = 0.0;

    auto charge_psram = [&](int op_cyc) -> int {
        int wait = 0;
        if (cyc < psram_free_cyc) wait += (int)(psram_free_cyc - cyc);
        disp_blk_acc += disp_avg_blk;
        int dblk = (int)disp_blk_acc;
        disp_blk_acc -= dblk;
        st.cyc_disp_blk += dblk;
        int total = wait + op_cyc + dblk;
        psram_free_cyc = cyc + total + cfg.psram_tcmd_cyc;
        return total;
    };

    uint8_t prev_load_rd = 0;
    uint32_t last_ic_line = 0xFFFFFFFFu;

    for (size_t i = 0; i < tr.size(); i++) {
        const auto& r = tr[i];
        st.inst++;
        st.cyc_retire++;
        cyc++;

        // 1. Instruction Fetch: ITLB + I-Cache (check per 32B line)
        uint32_t ic_line = r.pa_pc >> 5;
        if (ic_line != last_ic_line) {
            last_ic_line = ic_line;
            if (r.satp_en && r.priv != 3) {
                bool was_sup = false;
                if (!itlb.lookup_and_fill(r.pc, r.pa_pc, was_sup)) {
                    st.itlb_misses++;
                    // Superpage = 1 L1 PTE read; 4KB page = L1 + L0 PTE read (via D-Cache/PSRAM!)
                    int levels = was_sup ? 1 : 2;
                    int ptw_c = levels * (cfg.dc_wb ? (int)(charge_psram(cfg.psram_rd_cyc) * 0.4 + 4)
                                                    : charge_psram(cfg.psram_rd_cyc));
                    st.cyc_tlb_ptw += ptw_c;
                    cyc += ptw_c;
                }
            }
            int ic_res = ic.access(r.pa_pc, false, false);
            if (ic_res == 0) {
                st.ic_hits++;
            } else {
                st.ic_misses++;
                if (is_flash_pa(r.pa_pc)) {
                    int lat = cfg.xip_miss_cyc;
                    if (cfg.xip_stream_cyc > 0 && pref_valid && (r.pa_pc & ~31u) == pref_line_pa) {
                        st.ic_pref_hits++;
                        int rem = (cyc < pref_ready_cyc) ? (int)(pref_ready_cyc - cyc) : 0;
                        lat = rem + 8; // Already streaming! Just finish + 8 AXI beats
                        pref_line_pa   = (r.pa_pc & ~31u) + 32u;
                        pref_ready_cyc = cyc + lat + cfg.xip_stream_cyc;
                    } else if (cfg.xip_stream_cyc > 0) {
                        pref_valid     = true;
                        pref_line_pa   = (r.pa_pc & ~31u) + 32u;
                        pref_ready_cyc = cyc + lat + cfg.xip_stream_cyc;
                    }
                    st.cyc_ic_xip += lat;
                    cyc += lat;
                } else if (is_ram_any_pa(r.pa_pc)) {
                    int lat = charge_psram(cfg.psram_rd_cyc);
                    st.cyc_ic_ram += lat;
                    cyc += lat;
                } else {
                    st.cyc_ic_ram += 10; // BootROM
                    cyc += 10;
                }
            }
        } else {
            st.ic_hits++;
        }

        // 2. Load-Use Interlock
        if (prev_load_rd != 0 && (r.rs1 == prev_load_rd || r.rs2 == prev_load_rd)) {
            st.cyc_load_use += 1;
            cyc += 1;
        }
        prev_load_rd = ((r.flags & (FL_LOAD | FL_AMO)) && (r.flags & FL_RD_WE)) ? r.rd : 0;

        // 3. Execution Unit Latency (MUL / DIV / SHIFT / CSR)
        if (r.flags & FL_MUL) {
            int c = cfg.dsp_mul ? 1 : 33; // 2c DSP (+1 stall) vs 34c iterative (+33 stall)
            st.cyc_muldiv += c;
            cyc += c;
        } else if (r.flags & FL_DIV) {
            int c = 34;
            st.cyc_muldiv += c;
            cyc += c;
        } else if (r.flags & FL_SHIFT) {
            int c = cfg.dsp_shift ? 0 : (r.shamt ? ((int)r.shamt + 1) : 1);
            st.cyc_shift += c;
            cyc += c;
        } else if (r.flags & FL_CSR) {
            st.cyc_csr += 1;
            cyc += 1;
        }

        // 4. Data Memory Access (LOAD / STORE / AMO)
        bool is_ld  = (r.flags & FL_LOAD)  != 0;
        bool is_st  = (r.flags & FL_STORE) != 0;
        bool is_amo = (r.flags & FL_AMO)   != 0;
        if (is_ld || is_st || is_amo) {
            if (r.satp_en && r.priv != 3) {
                bool was_sup = false;
                if (!dtlb.lookup_and_fill(r.mem_va, r.mem_pa, was_sup)) {
                    st.dtlb_misses++;
                    int levels = was_sup ? 1 : 2;
                    int ptw_c = levels * (cfg.dc_wb ? (int)(charge_psram(cfg.psram_rd_cyc) * 0.4 + 4)
                                                    : charge_psram(cfg.psram_rd_cyc));
                    st.cyc_tlb_ptw += ptw_c;
                    cyc += ptw_c;
                }
            }
            if (cfg.dc_hit_stall > 0) {
                st.cyc_dc_hit_oh += cfg.dc_hit_stall;
                cyc += cfg.dc_hit_stall;
            }
            // Match zeprv_pkg::is_cacheable_pa: BOTH RAM (0x8000_0000..0x8079_FFFF) AND Flash .rodata
            // (0x2000_0000..0x203F_FFFF, read-only) are cacheable in D-Cache!
            // ONLY dual-FB (0x807A_0000..0x807F_FFFF) and MMIO are non-cacheable/WT!
            bool is_ro_flash = is_flash_pa(r.mem_pa);
            bool cacheable   = is_ram_wb_pa(r.mem_pa) || is_ro_flash;
            bool is_fb_wt    = (r.mem_pa >= 0x807A0000u && r.mem_pa < 0x80800000u);
            if (!cacheable) {
                if (is_fb_wt) {
                    int c = (is_st || is_amo) ? charge_psram(cfg.psram_wr4_cyc)
                                              : charge_psram(cfg.psram_rd_cyc);
                    if (is_st) st.cyc_dc_wt += c; else st.cyc_dc_miss += c;
                    cyc += c;
                } else {
                    // MMIO / CLINT / PLIC / UART / SPI_SD
                    st.cyc_dc_miss += cfg.mmio_cyc;
                    cyc += cfg.mmio_cyc;
                }
            } else {
                int res = dc.access(r.mem_pa, (is_st || is_amo) && !is_ro_flash, cfg.dc_wb);
                if (res == 0) {
                    st.dc_hits++;
                    if ((is_st || is_amo) && !cfg.dc_wb && !is_ro_flash) {
                        int c = charge_psram(cfg.psram_wr4_cyc);
                        st.cyc_dc_wt += c;
                        cyc += c;
                    }
                } else {
                    st.dc_misses++;
                    if (is_st && !cfg.dc_wb && !is_ro_flash) {
                        int c = charge_psram(cfg.psram_wr4_cyc);
                        st.cyc_dc_wt += c;
                        cyc += c;
                    } else {
                        if (res == 2) {
                            st.dc_evicts++;
                            int wc = charge_psram(cfg.psram_wr32_cyc);
                            st.cyc_dc_miss += wc;
                            cyc += wc;
                        }
                        int rc = is_ro_flash ? cfg.xip_miss_cyc : charge_psram(cfg.psram_rd_cyc);
                        st.cyc_dc_miss += rc;
                        cyc += rc;
                    }
                }
            }
        }

        // 5. FENCE.I / SFENCE.VMA
        if (r.flags & FL_FENCE_I) {
            ic.invalidate_all();
            pref_valid = false;
            int dirty = cfg.dc_wb ? dc.count_and_clean_dirty() : 0;
            int fc = 4 + dirty * charge_psram(cfg.psram_wr32_cyc);
            st.cyc_fence_i += fc;
            cyc += fc;
            last_ic_line = 0xFFFFFFFFu;
        }
        if (r.flags & FL_SFENCE) {
            itlb.flush();
            dtlb.flush();
            st.cyc_br_flush += 3;
            cyc += 3;
            last_ic_line = 0xFFFFFFFFu;
        }

        // 6. Branches / Jumps / XRET & BTB
        bool is_ctrl = (r.flags & (FL_BRANCH | FL_JAL | FL_JALR)) != 0;
        if (is_ctrl) {
            st.br_total++;
            bool taken = (r.flags & FL_TAKEN) != 0;
            if (cfg.btb_entries == 0) {
                if (taken) {
                    st.br_mispred++;
                    st.cyc_br_flush += 3;
                    cyc += 3;
                    last_ic_line = 0xFFFFFFFFu;
                }
            } else {
                uint32_t idx = (r.pc >> 1) & (uint32_t)(cfg.btb_entries - 1);
                uint32_t tag = r.pc >> 8;
                auto& e = btb[idx];
                bool pred_t = e.valid && (e.tag == tag) && (e.ctr >= 2);
                bool hit_ok = (pred_t == taken) && (!taken || e.target == r.mem_va);
                if (!hit_ok) {
                    st.br_mispred++;
                    st.cyc_br_flush += 3;
                    cyc += 3;
                    last_ic_line = 0xFFFFFFFFu;
                }
                if (taken) {
                    if (!e.valid || e.tag != tag) {
                        e.valid = true; e.tag = tag; e.target = r.mem_va; e.ctr = 2;
                    } else {
                        e.target = r.mem_va;
                        if (e.ctr < 3) e.ctr++;
                    }
                } else if (e.valid && e.tag == tag) {
                    if (e.ctr > 0) e.ctr--;
                }
            }
        } else if (r.flags & FL_XRET) {
            st.cyc_br_flush += 3;
            cyc += 3;
            last_ic_line = 0xFFFFFFFFu;
        }
    }
    return st;
}

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: perf_sim <trace.bin> [mode=all]\n";
        return 1;
    }
    std::ifstream ifs(argv[1], std::ios::binary | std::ios::ate);
    if (!ifs) { std::cerr << "Cannot open " << argv[1] << "\n"; return 1; }
    size_t sz = (size_t)ifs.tellg();
    ifs.seekg(0);
    size_t n = sz / sizeof(TraceRec);
    std::vector<TraceRec> tr(n);
    ifs.read(reinterpret_cast<char*>(tr.data()), n * sizeof(TraceRec));

    auto make_cfg = [](const std::string& name, double sys_mhz, double pratio,
                       int ic_kb, int ic_w, int dc_kb, int dc_w, bool dc_wb, int dc_h,
                       int itlb, int dtlb, int btb, bool dmul, bool dsh,
                       int xip_m, int xip_s, bool hdmi, bool ips_cont) -> Config {
        Config c;
        c.name = name; c.sys_mhz = sys_mhz; c.psram_ratio = pratio;
        c.ic_kb = ic_kb; c.ic_ways = ic_w; c.dc_kb = dc_kb; c.dc_ways = dc_w;
        c.dc_wb = dc_wb; c.dc_hit_stall = dc_h;
        c.itlb_entries = itlb; c.dtlb_entries = dtlb; c.btb_entries = btb;
        c.dsp_mul = dmul; c.dsp_shift = dsh;
        c.xip_miss_cyc = xip_m; c.xip_stream_cyc = xip_s;
        c.hdmi_on = hdmi; c.ips_continuous = ips_cont;
        if (pratio >= 3.5) {
            // 4:1 mode (PSRAM clk_out = 2x sys_clk -> Tcmd=7 sys_clk, rd=17, wr32=12, wr4=7)
            c.psram_rd_cyc = 17; c.psram_wr32_cyc = 12; c.psram_wr4_cyc = 7; c.psram_tcmd_cyc = 7;
        } else {
            // 2:1 mode (PSRAM clk_out = 1x sys_clk -> Tcmd=14 sys_clk, rd=24, wr32=15, wr4=10)
            c.psram_rd_cyc = 24; c.psram_wr32_cyc = 15; c.psram_wr4_cyc = 10; c.psram_tcmd_cyc = 14;
        }
        return c;
    };

    std::vector<Config> cfgs;
    // --- Progressive Ablation (at 36 MHz baseline -> 50 MHz v2) ---
    cfgs.push_back(make_cfg("00_Baseline_36M_4K1W_WT_18M",     36.0, 2.0,  4,1, 4,1,false,2, 1,1,   0,false,false, 344,  0, true,  true));
    cfgs.push_back(make_cfg("01_+DSP_Shift_Mul",               36.0, 2.0,  4,1, 4,1,false,2, 1,1,   0, true, true, 344,  0, true,  true));
    cfgs.push_back(make_cfg("02_+4x4_TLB",                     36.0, 2.0,  4,1, 4,1,false,2, 4,4,   0, true, true, 344,  0, true,  true));
    cfgs.push_back(make_cfg("03_+8K2W_WB_DC_1cHit",            36.0, 2.0,  4,1, 8,2, true,0, 4,4,   0, true, true, 344,  0, true,  true));
    cfgs.push_back(make_cfg("04_+128_BTB",                     36.0, 2.0,  4,1, 8,2, true,0, 4,4, 128, true, true, 344,  0, true,  true));
    cfgs.push_back(make_cfg("05_+0xBB_2xXIP_NoPref",           36.0, 2.0,  4,1, 8,2, true,0, 4,4, 128, true, true,  80,  0, true,  true));
    cfgs.push_back(make_cfg("06_+64B_StreamPref_ipsDirty",     36.0, 2.0,  4,1, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));

    // --- Matrix: 3 Clock Ratios x 3 I-Cache Sizes (8K 2W / 12K 3W / 16K 2W) + 8x8 TLB & 1x XIP fallback ---
    // Candidate A: 2:1 / 2:1 (100 : 100 : 50 MHz)
    cfgs.push_back(make_cfg("A1_50M_2to1_IC8K2W_TLB4",         50.0, 2.0,  8,2, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));
    cfgs.push_back(make_cfg("A2_50M_2to1_IC12K3W_TLB4",        50.0, 2.0, 12,3, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));
    cfgs.push_back(make_cfg("A3_50M_2to1_IC16K2W_TLB4",        50.0, 2.0, 16,2, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));
    cfgs.push_back(make_cfg("A4_50M_2to1_IC16K2W_TLB8",        50.0, 2.0, 16,2, 8,2, true,0, 8,8, 128, true, true,  80, 64, true, false));
    cfgs.push_back(make_cfg("A5_50M_2to1_IC16K2W_1xXIP_FB",    50.0, 2.0, 16,2, 8,2, true,0, 4,4, 128, true, true, 152,128, true, false));
    cfgs.push_back(make_cfg("A6_50M_2to1_IC16K2W_NoHDMI",      50.0, 2.0, 16,2, 8,2, true,0, 4,4, 128, true, true,  80, 64,false, false));

    // Candidate A-48: 2:1 / 2:1 (96 : 96 : 48 MHz)
    cfgs.push_back(make_cfg("A7_48M_2to1_IC16K2W_TLB4",        48.0, 2.0, 16,2, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));

    // Candidate B: 4:1 / 2:1 (162 : 81 : 40.5 MHz)
    cfgs.push_back(make_cfg("B1_40.5M_4to1_IC8K2W_TLB4",       40.5, 4.0,  8,2, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));
    cfgs.push_back(make_cfg("B2_40.5M_4to1_IC12K3W_TLB4",      40.5, 4.0, 12,3, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));
    cfgs.push_back(make_cfg("B3_40.5M_4to1_IC16K2W_TLB4",      40.5, 4.0, 16,2, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));
    cfgs.push_back(make_cfg("B4_40.5M_4to1_IC16K2W_TLB8",      40.5, 4.0, 16,2, 8,2, true,0, 8,8, 128, true, true,  80, 64, true, false));

    // Candidate C: 4:1 / 2:1 (144 : 72 : 36.0 MHz)
    cfgs.push_back(make_cfg("C1_36M_4to1_IC8K2W_TLB4",         36.0, 4.0,  8,2, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));
    cfgs.push_back(make_cfg("C2_36M_4to1_IC16K2W_TLB4",        36.0, 4.0, 16,2, 8,2, true,0, 4,4, 128, true, true,  80, 64, true, false));

    std::printf("name,sys_mhz,inst,cycles,ipc,cpi,mips,ic_hr,dc_hr,br_acc,c_xip,c_dc_wt,c_dc_m,c_dc_h,c_ptw,c_sh,c_md,c_br,c_lu,c_disp\n");
    for (const auto& c : cfgs) {
        Stats s = run_sim(tr, c);
        uint64_t tot = s.cyc_retire + s.cyc_ic_xip + s.cyc_ic_ram + s.cyc_dc_wt + s.cyc_dc_miss +
                       s.cyc_dc_hit_oh + s.cyc_tlb_ptw + s.cyc_fence_i + s.cyc_muldiv + s.cyc_shift +
                       s.cyc_csr + s.cyc_load_use + s.cyc_br_flush;
        double ins = s.inst ? (double)s.inst : 1.0;
        double ipc = ins / (double)tot;
        double cpi = (double)tot / ins;
        double mips = ipc * c.sys_mhz;
        double ic_hr = (s.ic_hits + s.ic_misses) ? 100.0 * s.ic_hits / (s.ic_hits + s.ic_misses) : 100.0;
        double dc_hr = (s.dc_hits + s.dc_misses) ? 100.0 * s.dc_hits / (s.dc_hits + s.dc_misses) : 100.0;
        double br_acc = s.br_total ? 100.0 * (s.br_total - s.br_mispred) / s.br_total : 100.0;
        std::printf("%s,%.1f,%llu,%llu,%.4f,%.3f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
            c.name.c_str(), c.sys_mhz, (unsigned long long)s.inst, (unsigned long long)tot,
            ipc, cpi, mips, ic_hr, dc_hr, br_acc,
            s.cyc_ic_xip / ins, s.cyc_dc_wt / ins, s.cyc_dc_miss / ins, s.cyc_dc_hit_oh / ins,
            s.cyc_tlb_ptw / ins, s.cyc_shift / ins, s.cyc_muldiv / ins, s.cyc_br_flush / ins,
            s.cyc_load_use / ins, s.cyc_disp_blk / ins);
    }
    return 0;
}
