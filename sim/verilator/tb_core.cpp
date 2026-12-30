// Verilator Core Testbench for ZEP-RV32 (RV32IMAC + Sv32 MMU)
// Loads ELF32 binaries directly into 8 MB RAM (0x8000_0000) and/or 4 MB Flash XIP (0x2000_0000),
// supports riscv-tests HTIF `tohost` protocol + virtual UART stdout + cycle/IPC/cache telemetry!
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "Vzeprv_core.h"
#include "Vzeprv_core___024root.h"
#include "verilated.h"

// Minimal ELF32 structures (portable on macOS)
struct Elf32_Ehdr {
    uint8_t  e_ident[16];
    uint16_t e_type, e_machine;
    uint32_t e_version, e_entry, e_phoff, e_shoff, e_flags;
    uint16_t e_ehsize, e_phentsize, e_phnum, e_shentsize, e_shnum, e_shstrndx;
};
struct Elf32_Phdr {
    uint32_t p_type, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_flags, p_align;
};
struct Elf32_Shdr {
    uint32_t sh_name, sh_type, sh_flags, sh_addr, sh_offset, sh_size, sh_link, sh_info, sh_addralign, sh_entsize;
};
struct Elf32_Sym {
    uint32_t st_name, st_value, st_size;
    uint8_t  st_info, st_other;
    uint16_t st_shndx;
};

static constexpr uint32_t RAM_BASE   = 0x80000000u;
static constexpr uint32_t RAM_SIZE   = 8u * 1024u * 1024u;
static constexpr uint32_t FLASH_BASE = 0x20000000u;
static constexpr uint32_t FLASH_SIZE = 4u * 1024u * 1024u;
static constexpr uint32_t UART_TX    = 0x10000000u;
static constexpr uint32_t UART_LSR   = 0x10000014u;
static constexpr uint32_t CLINT_MSIP = 0x02000000u;
static constexpr uint32_t CLINT_CMP  = 0x02004000u;
static constexpr uint32_t CLINT_TIME = 0x0200BFF8u;

struct SimMemory {
    std::vector<uint8_t> ram;
    std::vector<uint8_t> flash;
    uint32_t tohost_addr = 0;
    bool     tohost_written = false;
    uint32_t tohost_val = 0;
    uint32_t msip = 0;
    uint64_t mtimecmp = ~0ULL;
    uint64_t mtime = 0;
    int      ram_latency = 2;     // Realistic PSRAM burst initial latency
    int      flash_latency = 10;  // Realistic 0x3B Dual-XIP initial latency
    std::string uart_log;

    SimMemory() : ram(RAM_SIZE, 0), flash(FLASH_SIZE, 0xFF) {}

    bool load_elf(const std::string& path, uint32_t& entry_out) {
        std::ifstream ifs(path, std::ios::binary);
        if (!ifs) return false;
        std::vector<uint8_t> buf((std::istreambuf_iterator<char>(ifs)), {});
        if (buf.size() < sizeof(Elf32_Ehdr)) return false;

        Elf32_Ehdr eh;
        std::memcpy(&eh, buf.data(), sizeof(eh));
        if (eh.e_ident[0] != 0x7F || eh.e_ident[1] != 'E' || eh.e_ident[2] != 'L' || eh.e_ident[3] != 'F')
            return false;
        entry_out = eh.e_entry;

        // Load PT_LOAD segments (clamp cleanly even if ld aligns p_paddr below RAM_BASE!)
        for (int i = 0; i < eh.e_phnum; ++i) {
            Elf32_Phdr ph;
            std::memcpy(&ph, buf.data() + eh.e_phoff + i * eh.e_phentsize, sizeof(ph));
            if (ph.p_type != 1 /* PT_LOAD */) continue;
            uint32_t pa = ph.p_paddr ? ph.p_paddr : ph.p_vaddr;
            for (uint32_t off = 0; off < ph.p_memsz; ++off) {
                uint32_t a = pa + off;
                uint8_t val = (off < ph.p_filesz && ph.p_offset + off < buf.size())
                              ? buf[ph.p_offset + off] : 0u;
                if (a >= RAM_BASE && a < RAM_BASE + RAM_SIZE)
                    ram[a - RAM_BASE] = val;
                else if (a >= FLASH_BASE && a < FLASH_BASE + FLASH_SIZE)
                    flash[a - FLASH_BASE] = val;
            }
        }

        // Find `tohost` symbol for riscv-tests
        for (int i = 0; i < eh.e_shnum; ++i) {
            Elf32_Shdr sh;
            std::memcpy(&sh, buf.data() + eh.e_shoff + i * eh.e_shentsize, sizeof(sh));
            if (sh.sh_type != 2 /* SHT_SYMTAB */) continue;
            Elf32_Shdr str_sh;
            std::memcpy(&str_sh, buf.data() + eh.e_shoff + sh.sh_link * eh.e_shentsize, sizeof(str_sh));
            const char* strtab = reinterpret_cast<const char*>(buf.data() + str_sh.sh_offset);
            int nsym = sh.sh_size / sizeof(Elf32_Sym);
            for (int s = 0; s < nsym; ++s) {
                Elf32_Sym sym;
                std::memcpy(&sym, buf.data() + sh.sh_offset + s * sizeof(Elf32_Sym), sizeof(sym));
                if (sym.st_name < str_sh.sh_size) {
                    if (std::strcmp(strtab + sym.st_name, "tohost") == 0) {
                        tohost_addr = sym.st_value;
                    }
                }
            }
        }
        return true;
    }

    uint32_t read32(uint32_t addr, bool& err) {
        err = false;
        if (addr >= RAM_BASE && addr < RAM_BASE + RAM_SIZE) {
            uint32_t v; std::memcpy(&v, ram.data() + (addr - RAM_BASE), 4); return v;
        }
        if (addr >= FLASH_BASE && addr < FLASH_BASE + FLASH_SIZE) {
            uint32_t v; std::memcpy(&v, flash.data() + (addr - FLASH_BASE), 4); return v;
        }
        if (addr == UART_LSR)      return 0x60u; // THRE + TEMT ready
        if (addr == CLINT_MSIP)    return msip;
        if (addr == CLINT_CMP)     return (uint32_t)mtimecmp;
        if (addr == CLINT_CMP + 4) return (uint32_t)(mtimecmp >> 32);
        if (addr == CLINT_TIME)    return (uint32_t)mtime;
        if (addr == CLINT_TIME + 4)return (uint32_t)(mtime >> 32);
        return 0;
    }

    void write32(uint32_t addr, uint32_t data, uint8_t wstrb, bool& err) {
        err = false;
        if (tohost_addr != 0 && addr == tohost_addr && data != 0) {
            tohost_written = true;
            tohost_val = data;
        }
        if (addr >= RAM_BASE && addr < RAM_BASE + RAM_SIZE) {
            uint32_t off = addr - RAM_BASE;
            for (int b = 0; b < 4; ++b)
                if (wstrb & (1u << b)) ram[off + b] = (uint8_t)((data >> (b * 8)) & 0xFFu);
            return;
        }
        if (addr == UART_TX) {
            char ch = (char)(data & 0xFFu);
            uart_log.push_back(ch);
            std::fputc(ch, stdout);
            std::fflush(stdout);
            return;
        }
        if (addr == CLINT_MSIP)    { msip = data & 1u; return; }
        if (addr == CLINT_CMP)     { mtimecmp = (mtimecmp & 0xFFFFFFFF00000000ULL) | data; return; }
        if (addr == CLINT_CMP + 4) { mtimecmp = (mtimecmp & 0x00000000FFFFFFFFULL) | ((uint64_t)data << 32); return; }
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    std::string elf_path, trace_out_path;
    uint64_t max_cycles = 500000;
    int ram_lat = 2, flash_lat = 10;
    bool quiet = false, trace = false, trace_traps = false, cpi_stack = false;

    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--max-cycles" && i + 1 < argc) max_cycles = std::stoull(argv[++i]);
        else if (a == "--ram-lat" && i + 1 < argc) ram_lat = std::stoi(argv[++i]);
        else if (a == "--flash-lat" && i + 1 < argc) flash_lat = std::stoi(argv[++i]);
        else if (a == "--trace-out" && i + 1 < argc) trace_out_path = argv[++i];
        else if (a == "--cpi-stack") cpi_stack = true;
        else if (a == "--quiet") quiet = true;
        else if (a == "--trace") trace = true;
        else if (a == "--trace-traps") trace_traps = true;
        else if (a[0] != '-') elf_path = a;
    }
    if (elf_path.empty()) {
        std::cerr << "Usage: Vzeprv_core <elf32> [--max-cycles N] [--ram-lat N] [--flash-lat N]\n";
        return 2;
    }

    SimMemory mem;
    mem.ram_latency = ram_lat;
    mem.flash_latency = flash_lat;
    uint32_t entry = 0;
    if (!mem.load_elf(elf_path, entry)) {
        std::cerr << "[FAIL] Cannot load ELF32: " << elf_path << "\n";
        return 2;
    }

    auto* dut = new Vzeprv_core;
    dut->rst_n = 0;
    dut->irq_m_soft_i = 0;
    dut->irq_m_timer_i = 0;
    dut->irq_m_ext_i = 0;
    dut->irq_s_ext_i = 0;
    dut->mtime_i = 0;
    dut->dbg_halt_req_i = 0;
    dut->bus_gnt_i = 0;
    dut->bus_rvalid_i = 0;
    dut->bus_rdata_i = 0;
    dut->bus_err_i = 0;

    for (int i = 0; i < 6; ++i) {
        dut->clk = 0; dut->eval();
        dut->clk = 1; dut->eval();
    }
    dut->rst_n = 1;

    // Bus responder state (supports burst length 1, 4, 8 words with configurable latency)
    bool     bus_active = false;
    bool     bus_we = false;
    uint32_t bus_addr = 0;
    uint32_t bus_wdata = 0;
    uint8_t  bus_wstrb = 0;
    int      bus_beats_rem = 0;
    int      bus_wait = 0;

    uint64_t cycles = 0, instret = 0;
    uint64_t ic_hits = 0, ic_misses = 0, dc_hits = 0, dc_misses = 0, br_mispreds = 0;
    std::ofstream trace_ofs;
    uint64_t trace_cnt = 0;
    if (!trace_out_path.empty()) {
        trace_ofs.open(trace_out_path, std::ios::binary);
    }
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

    for (cycles = 0; cycles < max_cycles; ++cycles) {
        mem.mtime = cycles;
        dut->mtime_i = mem.mtime;
        dut->irq_m_soft_i  = mem.msip & 1u;
        dut->irq_m_timer_i = (mem.mtime >= mem.mtimecmp) ? 1u : 0u;

        // Drive combinational gnt when bus idle
        dut->bus_gnt_i = (!bus_active && dut->bus_req_o) ? 1u : 0u;

        // Drive rvalid for current cycle
        dut->bus_rvalid_i = 0;
        dut->bus_rdata_i  = 0;
        dut->bus_err_i    = 0;
        bool fire_resp = false;
        if (bus_active) {
            if (bus_wait > 0) {
                bus_wait--;
            } else {
                fire_resp = true;
                bool err = false;
                if (bus_we) {
                    mem.write32(bus_addr, dut->bus_wdata_o, dut->bus_wstrb_o, err);
                    dut->bus_rdata_i = 0;
                } else {
                    dut->bus_rdata_i = mem.read32(bus_addr, err);
                }
                dut->bus_rvalid_i = 1;
                dut->bus_err_i    = err ? 1u : 0u;
            }
        }

        // Rising edge
        dut->clk = 0; dut->eval();
        // Re-check gnt after combinational eval
        dut->bus_gnt_i = (!bus_active && dut->bus_req_o) ? 1u : 0u;
        dut->eval();

        bool accept_req = (!bus_active && dut->bus_req_o);
        uint32_t req_addr  = dut->bus_addr_o;
        bool     req_we    = dut->bus_we_o;
        uint32_t req_wdata = dut->bus_wdata_o;
        uint8_t  req_wstrb = dut->bus_wstrb_o;
        int      req_len   = (int)dut->bus_len_o + 1;

        // Snoop Write-Back D-Cache store commits to HTIF `tohost` (works for both -p- & -v-!)
        bool     st_commit = dut->sim_st_commit_o;
        uint32_t st_pa     = dut->sim_st_pa_o;
        uint32_t st_wdata  = dut->sim_st_wdata_o;

        dut->clk = 1; dut->eval();

        if (trace_traps && dut->rootp->zeprv_core__DOT__trap_en) {
            auto* r = dut->rootp;
            std::printf("[TRAP] c=%llu priv=%u pc=%08x cause=%u\n",
                (unsigned long long)cycles,
                (unsigned)r->zeprv_core__DOT__u_csr__DOT__priv_r,
                r->zeprv_core__DOT__ex0_pc,
                (unsigned)r->zeprv_core__DOT__trap_cause);
        }

        if (st_commit && mem.tohost_addr != 0 && (st_pa & ~3u) == mem.tohost_addr && st_wdata != 0) {
            mem.tohost_written = true;
            mem.tohost_val     = st_wdata;
        }

        if (trace && cycles < 30) {
            auto* r = dut->rootp;
            std::printf("c=%2llu fpc=%08x ifq=%u ex0=%u(%08x raw=%08x) trap=%u cause=%u wb=%u\n",
                (unsigned long long)cycles,
                r->zeprv_core__DOT__fetch_pc,
                (unsigned)r->zeprv_core__DOT__id0_valid,
                (unsigned)r->zeprv_core__DOT__ex0_valid,
                r->zeprv_core__DOT__ex0_pc,
                (unsigned)r->zeprv_core__DOT__ex0_csr_addr,
                (unsigned)r->zeprv_core__DOT__trap_en,
                (unsigned)r->zeprv_core__DOT__trap_cause,
                (unsigned)dut->perf_retire_o);
        }

        // Accumulate performance counters
        instret     += dut->perf_retire_o;
        ic_hits     += dut->perf_ic_hit_o;
        ic_misses   += dut->perf_ic_miss_o;
        dc_hits     += dut->perf_dc_hit_o;
        dc_misses   += dut->perf_dc_miss_o;
        br_mispreds += dut->perf_br_mispred_o;

        if (trace_ofs.is_open() && dut->rootp->zeprv_core__DOT__sim_tr_valid) {
            auto* r = dut->rootp;
            TraceRec tr;
            tr.pc      = r->zeprv_core__DOT__sim_tr_pc;
            tr.pa_pc   = tr.pc; // Bare-metal bench runs with satp=0
            uint16_t fl = (uint16_t)r->zeprv_core__DOT__sim_tr_flags;
            bool is_mem = (fl & 0x000Eu) != 0;
            tr.mem_va  = is_mem ? r->zeprv_core__DOT__sim_tr_mem_va : r->zeprv_core__DOT__sim_tr_br_tgt;
            tr.mem_pa  = tr.mem_va;
            tr.flags   = fl;
            tr.rd      = (uint8_t)r->zeprv_core__DOT__sim_tr_rd;
            tr.rs1     = (uint8_t)r->zeprv_core__DOT__sim_tr_rs1;
            tr.rs2     = (uint8_t)r->zeprv_core__DOT__sim_tr_rs2;
            tr.shamt   = (uint8_t)r->zeprv_core__DOT__sim_tr_shamt;
            tr.priv    = (uint8_t)r->zeprv_core__DOT__sim_tr_priv;
            tr.satp_en = (r->zeprv_core__DOT__sim_tr_satp >> 31) & 1u;
            trace_ofs.write(reinterpret_cast<const char*>(&tr), sizeof(tr));
            trace_cnt++;
        }

        // Advance bus state
        if (fire_resp) {
            bus_beats_rem--;
            bus_addr += 4;
            if (bus_beats_rem <= 0) {
                bus_active = false;
            }
        } else if (accept_req) {
            bus_active    = true;
            bus_we        = req_we;
            bus_addr      = req_addr;
            bus_wdata     = req_wdata;
            bus_wstrb     = req_wstrb;
            bus_beats_rem = req_len;
            bus_wait      = (req_addr >= FLASH_BASE && req_addr < FLASH_BASE + FLASH_SIZE)
                            ? mem.flash_latency : mem.ram_latency;
        }

        if (mem.tohost_written) break;
    }

    double ipc = cycles ? ((double)instret / (double)cycles) : 0.0;
    double ic_hr = (ic_hits + ic_misses) ? (100.0 * ic_hits / (ic_hits + ic_misses)) : 100.0;
    double dc_hr = (dc_hits + dc_misses) ? (100.0 * dc_hits / (dc_hits + dc_misses)) : 100.0;

    int rc = 0;
    if (mem.tohost_addr != 0) {
        if (!mem.tohost_written) {
            std::cerr << "[TIMEOUT] " << elf_path << " after " << cycles << " cycles (instret=" << instret << ")\n";
            rc = 1;
        } else if (mem.tohost_val == 1) {
            if (!quiet)
                std::cout << "[PASS] " << elf_path << " | cyc=" << cycles << " inst=" << instret
                          << " IPC=" << ipc << " I$=" << ic_hr << "% D$=" << dc_hr << "%\n";
            rc = 0;
        } else {
            std::cerr << "[FAIL] " << elf_path << " tohost=0x" << std::hex << mem.tohost_val
                      << std::dec << " (test #" << (mem.tohost_val >> 1) << ") cyc=" << cycles << "\n";
            rc = 1;
        }
    } else {
        // Non-HTIF binary: print telemetry summary
        std::cout << "[DONE] " << elf_path << " | cyc=" << cycles << " inst=" << instret
                  << " IPC=" << ipc << " I$=" << ic_hr << "% D$=" << dc_hr
                  << "% br_flush=" << br_mispreds << "\n";
    }

    if (cpi_stack) {
        auto* r = dut->rootp;
        double tot = r->zeprv_core__DOT__sim_cyc_total ? (double)r->zeprv_core__DOT__sim_cyc_total : 1.0;
        double ins = r->zeprv_core__DOT__sim_cyc_retire ? (double)r->zeprv_core__DOT__sim_cyc_retire : 1.0;
        auto pr = [&](const char* name, uint64_t v) {
            std::printf("  %-18s: %10llu cyc  (%5.2f%% | CPI +%6.3f)\n",
                name, (unsigned long long)v, 100.0 * v / tot, (double)v / ins);
        };
        std::printf("[CPI_STACK] %s | total=%llu retire=%llu IPC=%.4f CPI=%.3f trace=%llu\n",
            elf_path.c_str(),
            (unsigned long long)r->zeprv_core__DOT__sim_cyc_total,
            (unsigned long long)r->zeprv_core__DOT__sim_cyc_retire,
            ins / tot, tot / ins, (unsigned long long)trace_cnt);
        pr("retire",        r->zeprv_core__DOT__sim_cyc_retire);
        pr("ic_miss_xip",   r->zeprv_core__DOT__sim_cyc_ic_miss_xip);
        pr("ic_miss_ram",   r->zeprv_core__DOT__sim_cyc_ic_miss_ram);
        pr("dc_wt_write",   r->zeprv_core__DOT__sim_cyc_dc_wt_write);
        pr("dc_rd_miss",    r->zeprv_core__DOT__sim_cyc_dc_rd_miss);
        pr("dc_hit_oh",     r->zeprv_core__DOT__sim_cyc_dc_hit_oh);
        pr("tlb_ptw",       r->zeprv_core__DOT__sim_cyc_tlb_ptw);
        pr("fence_i",       r->zeprv_core__DOT__sim_cyc_fence_i);
        pr("muldiv",        r->zeprv_core__DOT__sim_cyc_muldiv);
        pr("shift",         r->zeprv_core__DOT__sim_cyc_shift);
        pr("csr",           r->zeprv_core__DOT__sim_cyc_csr);
        pr("load_use",      r->zeprv_core__DOT__sim_cyc_load_use);
        pr("br_trap_flush", r->zeprv_core__DOT__sim_cyc_br_trap_flush);
        pr("fe_other",      r->zeprv_core__DOT__sim_cyc_fe_other);
    }

    delete dut;
    return rc;
}
