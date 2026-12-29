// Full-System Verilator Testbench for ZEP-RV32 SoC (`zeprv_soc.sv`)
// Models:
//   - 8 MB Internal SiP PSRAM (Gowin PSRAM_HS 64-bit 4-beat burst protocol)
//   - 32 MB External 4x ESP-PSRAM64H (2-Rank x 8-bit Dual-QPI: 0x9F/0x35/0xEB/0x38)
//   - 4 MB P25Q32U SPI Flash (0x3B Dual-Output XIP + 0x03/0x9F/0x06/0x05/0x20/0x02)
//   - TF Card SPI (SDv2 CMD0/8/55/41/58/16/17/18/24 for Linux mmc_spi rootfs.ext2!)
//   - BL702 UART0 (TX stdout + RX injection)
//   - Dual Independent Display Capture (HDMI 640x480 -> PPM, ST7789 240x135 -> PPM)
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <queue>
#include <string>
#include <vector>

#include "Vzeprv_soc.h"
#include "Vzeprv_soc___024root.h"
#include "verilated.h"

// -----------------------------------------------------------------------------
// 1. 4 MB P25Q32U SPI Flash Model (0x3B Dual-Output XIP + Command Mode)
// -----------------------------------------------------------------------------
struct FlashModel {
    std::vector<uint8_t> mem;
    bool prev_cs = true;
    bool prev_clk = false;
    int  bit_cnt = 0;
    uint8_t cmd = 0;
    uint32_t addr = 0;
    bool wren = false;
    bool dual_out = false;
    uint8_t shift_in = 0;
    uint8_t tx_byte = 0xFF;
    uint8_t io0_out = 1, io1_out = 1;

    FlashModel() : mem(4 * 1024 * 1024, 0xFF) {}

    void load_bin(const std::string& path, uint32_t off = 0) {
        std::ifstream ifs(path, std::ios::binary);
        if (!ifs) return;
        ifs.read(reinterpret_cast<char*>(mem.data() + off), mem.size() - off);
        std::cout << "[tb_soc] Loaded Flash " << path << " (" << ifs.gcount() << " B @ +0x"
                  << std::hex << off << std::dec << ")\n";
    }

    uint8_t get_resp_byte(uint32_t byte_idx) {
        if (cmd == 0x9F) {
            if (byte_idx == 1) return 0x85; // Puya P25Q32U
            if (byte_idx == 2) return 0x60;
            if (byte_idx == 3) return 0x16;
            return 0xFF;
        }
        if (cmd == 0x05) return 0x00; // WIP=0
        if (cmd == 0x03 && byte_idx >= 4) {
            uint32_t a = (addr + (byte_idx - 4)) & 0x3FFFFFu;
            return mem[a];
        }
        if (cmd == 0x3B && byte_idx >= 5) {
            uint32_t a = (addr + (byte_idx - 5)) & 0x3FFFFFu;
            return mem[a];
        }
        return 0xFF;
    }

    void tick(bool cs_n, bool sclk, bool io0_in, bool io0_oe) {
        if (cs_n) {
            if (!prev_cs && cmd == 0x20 && wren) {
                uint32_t sec = addr & ~0xFFFu;
                if (sec + 4096 <= mem.size())
                    std::memset(mem.data() + sec, 0xFF, 4096);
                wren = false;
            }
            if (!prev_cs && cmd == 0x02) wren = false;
            bit_cnt = 0; cmd = 0; addr = 0; dual_out = false;
            io0_out = 1; io1_out = 1;
            prev_cs = true; prev_clk = sclk;
            return;
        }
        prev_cs = false;

        bool rise = (!prev_clk && sclk);
        bool fall = ( prev_clk && !sclk);
        prev_clk = sclk;

        if (rise) {
            if (!dual_out) {
                shift_in = (uint8_t)((shift_in << 1) | (io0_in ? 1 : 0));
                bit_cnt++;
                if (bit_cnt == 8) {
                    cmd = shift_in;
                    if (cmd == 0x06) wren = true;
                    if (cmd == 0x04) wren = false;
                } else if (bit_cnt == 16) {
                    addr = ((uint32_t)shift_in << 16);
                } else if (bit_cnt == 24) {
                    addr |= ((uint32_t)shift_in << 8);
                } else if (bit_cnt == 32) {
                    addr |= (uint32_t)shift_in;
                } else if (bit_cnt > 32 && cmd == 0x02 && wren && (bit_cnt % 8 == 0)) {
                    uint32_t off = (bit_cnt / 8) - 5;
                    uint32_t pg_base = addr & ~0xFFu;
                    uint32_t pa = pg_base | ((addr + off) & 0xFFu);
                    if (pa < mem.size()) mem[pa] &= shift_in;
                }
                if (cmd == 0x3B && bit_cnt == 40) {
                    dual_out = true;
                    bit_cnt = 0;
                    tx_byte = mem[addr & 0x3FFFFFu];
                    io1_out = (tx_byte >> 7) & 1;
                    io0_out = (tx_byte >> 6) & 1;
                }
            } else {
                // Dual-Output data phase: controller samples on falling edge, advance on rising/falling
                bit_cnt++;
            }
        }
        if (fall) {
            if (!dual_out) {
                if (bit_cnt >= 8) {
                    uint32_t b_idx = bit_cnt / 8;
                    uint32_t b_pos = bit_cnt % 8;
                    if (b_pos == 0) tx_byte = get_resp_byte(b_idx);
                    io1_out = (tx_byte >> (7 - b_pos)) & 1;
                }
            } else {
                // 4 clocks per byte (2 bits/clk: IO1=MSB, IO0=LSB)
                uint32_t nib_pair = bit_cnt % 4;
                uint32_t byte_off = bit_cnt / 4;
                tx_byte = mem[(addr + byte_off) & 0x3FFFFFu];
                int shift = 6 - (int)(nib_pair * 2);
                io1_out = (tx_byte >> (shift + 1)) & 1;
                io0_out = (tx_byte >> shift) & 1;
            }
        }
    }
};

// -----------------------------------------------------------------------------
// 2. External 32 MB 4x ESP-PSRAM64H Dual-QPI Model (2 Ranks x 16 MB)
// -----------------------------------------------------------------------------
struct ExtQpiPsramModel {
    bool present = true;
    std::vector<uint8_t> rank[2];
    bool qpi[2] = {false, false};
    bool prev_clk = false;
    bool prev_ce[2] = {true, true};
    int  step = 0;
    uint8_t cmd = 0;
    uint32_t chip_addr = 0;
    uint32_t byte_off = 0;
    uint8_t io_out = 0xFF;

    ExtQpiPsramModel(bool en = true) : present(en) {
        rank[0].assign(16 * 1024 * 1024, 0);
        rank[1].assign(16 * 1024 * 1024, 0);
    }

    void tick(bool ce0_n, bool ce1_n, bool sclk, uint8_t io_in, uint8_t io_oe) {
        int r = (!ce0_n) ? 0 : ((!ce1_n) ? 1 : -1);
        if (!present || r < 0) {
            step = 0; cmd = 0; chip_addr = 0; byte_off = 0; io_out = 0xFF;
            prev_clk = sclk; prev_ce[0] = ce0_n; prev_ce[1] = ce1_n;
            return;
        }
        bool rise = (!prev_clk && sclk);
        bool fall = ( prev_clk && !sclk);
        prev_clk = sclk;

        if (!qpi[r]) {
            // 1-bit SPI mode on IO0 (Chip0) + IO4 (Chip1)
            if (rise) {
                if (step < 8) {
                    cmd = (uint8_t)((cmd << 1) | (io_in & 1));
                    if (step == 7 && cmd == 0x35) qpi[r] = true;
                }
                step++;
            }
            if (fall && cmd == 0x9F && step >= 32 && step < 48) {
                // SPI Mode 0: drive MISO on falling edge so master samples cleanly on next rising edge!
                // Return MFG=0x0D, KGD=0x5D (0x0D5D) on both IO1 & IO5
                uint16_t id16 = 0x0D5Du;
                int b = (id16 >> (47 - step)) & 1;
                io_out = (uint8_t)((b << 5) | (b << 1));
            }
        } else {
            // 8-bit Dual-QPI mode (Chip0=IO[3:0], Chip1=IO[7:4])
            if (rise) {
                if (step == 0) cmd = (uint8_t)((io_in & 0xF) << 4);
                else if (step == 1) cmd |= (io_in & 0xF);
                else if (step >= 2 && step <= 7) chip_addr = (chip_addr << 4) | (io_in & 0xF);
                else if (cmd == 0x38 && step >= 8) {
                    uint32_t pa = ((chip_addr << 1) + byte_off) & 0xFFFFFFu;
                    rank[r][pa] = io_in;
                    byte_off++;
                }
                step++;
            }
            if (fall && cmd == 0xEB && step >= 14) {
                uint32_t pa = ((chip_addr << 1) + byte_off) & 0xFFFFFFu;
                io_out = rank[r][pa];
                byte_off++;
            }
        }
    }
};

// -----------------------------------------------------------------------------
// 3. TF Card SPI (SDv2 Block Device with CRC16 & CMD18/12/13/59/ACMD51 for Linux mmc_spi!)
// -----------------------------------------------------------------------------
struct SdSpiModel {
    std::vector<uint8_t> img;
    bool prev_clk = false;
    int  bit_cnt = 0;
    uint8_t rx_sh = 0, tx_sh = 0xFF;
    uint8_t cmd_buf[6] = {};
    int  cmd_pos = 0;
    bool app_cmd = false;
    bool idle = true;
    std::queue<uint8_t> resp_q;
    bool multi_rd = false;
    uint32_t multi_lba = 0;
    bool wr_data_mode = false;
    bool wr_multi = false;
    uint32_t wr_lba = 0;
    int  wr_idx = 0;
    uint8_t wr_blk[515] = {};
    bool miso = true;

    static uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
        uint16_t crc = 0;
        for (size_t i = 0; i < len; i++) {
            crc ^= (uint16_t)data[i] << 8;
            for (int b = 0; b < 8; b++)
                crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
        return crc;
    }

    void push_data_block(const uint8_t* data, size_t len) {
        resp_q.push(0xFF); // SD SPI Spec N_AC (>= 1 idle byte before 0xFE; consumed by Linux mmc_spi early_status!)
        resp_q.push(0xFE);
        for (size_t i = 0; i < len; i++) resp_q.push(data[i]);
        uint16_t crc = crc16_ccitt(data, len);
        resp_q.push((uint8_t)(crc >> 8));
        resp_q.push((uint8_t)(crc & 0xFF));
    }

    void push_lba_block(uint32_t lba) {
        uint8_t blk[512] = {};
        size_t off = (size_t)lba * 512;
        if (off + 512 <= img.size()) std::memcpy(blk, img.data() + off, 512);
        push_data_block(blk, 512);
    }

    void load_img(const std::string& path) {
        std::ifstream ifs(path, std::ios::binary | std::ios::ate);
        if (!ifs) { img.assign(1024 * 1024, 0); return; }
        auto sz = ifs.tellg();
        ifs.seekg(0);
        img.resize((size_t)sz);
        ifs.read(reinterpret_cast<char*>(img.data()), sz);
        std::cout << "[tb_soc] Loaded TF card image " << path << " (" << img.size() << " B)\n";
    }

    void handle_byte(uint8_t b) {
        if (wr_data_mode) {
            if (wr_idx == 0) {
                if (wr_multi && b == 0xFD) {
                    wr_data_mode = false; wr_multi = false;
                    resp_q.push(0xFF);
                    return;
                }
                if (b == 0xFE || (wr_multi && b == 0xFC)) wr_idx = 1;
                return;
            }
            wr_blk[wr_idx - 1] = b;
            wr_idx++;
            if (wr_idx == 515) {
                size_t off = (size_t)wr_lba * 512;
                if (off + 512 <= img.size())
                    std::memcpy(img.data() + off, wr_blk, 512);
                resp_q.push(0x05); // Data accepted
                resp_q.push(0xFF);
                wr_idx = 0;
                if (wr_multi) wr_lba++;
                else wr_data_mode = false;
            }
            return;
        }

        if (cmd_pos == 0) {
            if ((b & 0xC0) == 0x40) { cmd_buf[0] = b; cmd_pos = 1; }
            return;
        }
        cmd_buf[cmd_pos++] = b;
        if (cmd_pos < 6) return;
        cmd_pos = 0;

        uint8_t c = cmd_buf[0] & 0x3F;
        uint32_t arg = ((uint32_t)cmd_buf[1] << 24) | ((uint32_t)cmd_buf[2] << 16) |
                       ((uint32_t)cmd_buf[3] << 8)  | (uint32_t)cmd_buf[4];
        bool is_acmd = app_cmd;
        app_cmd = false;
        // SD SPI Spec Table 7-5: N_CR >= 1 byte (0xFF) before every command response (required by Linux mmc_spi!)
        resp_q.push(0xFF);

        if (is_acmd) {
            if (c == 41) { idle = false; resp_q.push(0x00); return; }
            if (c == 13) { // ACMD13 SD_STATUS (R2 + 64-byte data block + CRC16!)
                resp_q.push(0x00); resp_q.push(0x00);
                uint8_t ssr[64] = {};
                push_data_block(ssr, 64);
                return;
            }
            if (c == 51) { // ACMD51 SEND_SCR (8 bytes + CRC16)
                resp_q.push(0x00);
                uint8_t scr[8] = {0x02, 0x35, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
                push_data_block(scr, 8);
                return;
            }
            resp_q.push((uint8_t)((idle ? 0x01 : 0x00) | 0x04));
            return;
        }

        uint8_t r1 = idle ? 0x01 : 0x00;
        switch (c) {
            case 0:  idle = true; multi_rd = false; resp_q.push(0x01); break;
            case 5:  // SDIO SEND_OP_COND -> illegal on SD memory card!
            case 6:  // SWITCH_FUNC -> not needed in SPI mode
            case 52: // SDIO IO_RW_DIRECT -> illegal on SD memory card!
                resp_q.push((uint8_t)(r1 | 0x04));
                break;
            case 8:  resp_q.push(0x01); resp_q.push(0x00); resp_q.push(0x00); resp_q.push(0x01); resp_q.push(0xAA); break;
            case 12: // STOP_TRANSMISSION
                multi_rd = false;
                while (!resp_q.empty()) resp_q.pop();
                resp_q.push(0xFF); // stuff byte
                resp_q.push(0xFF); // N_CR byte
                resp_q.push(0x00); // R1b ready
                break;
            case 13: // SEND_STATUS (R2 = 2 bytes)
                resp_q.push(0x00); resp_q.push(0x00);
                break;
            case 55: app_cmd = true; resp_q.push(r1); break;
            case 58: resp_q.push(r1); resp_q.push(0xC0); resp_q.push(0xFF); resp_q.push(0x80); resp_q.push(0x00); break; // SDHC CCS=1
            case 59: resp_q.push(r1); break; // CRC_ON_OFF
            case 16: resp_q.push(0x00); break;
            case 9: { // SEND_CSD (v2.0)
                resp_q.push(0x00);
                uint32_t c_size = (uint32_t)((img.size() / 524288) > 0 ? (img.size() / 524288 - 1) : 0);
                uint8_t csd[16] = {0x40,0x0E,0x00,0x32,0x5B,0x59,0x00,
                                   (uint8_t)((c_size>>16)&0x3F),(uint8_t)((c_size>>8)&0xFF),(uint8_t)(c_size&0xFF),
                                   0x7F,0x80,0x0A,0x40,0x00,0x01};
                push_data_block(csd, 16);
                break;
            }
            case 10: { // SEND_CID
                resp_q.push(0x00);
                uint8_t cid[16] = {0x03,'Z','E','Z','E','P','S','D',0x10,0x00,0x00,0x00,0x01,0x01,0x91,0x01};
                push_data_block(cid, 16);
                break;
            }
            case 17: // READ_SINGLE_BLOCK (SDHC: arg = LBA)
                resp_q.push(0x00);
                push_lba_block(arg);
                break;
            case 18: // READ_MULTIPLE_BLOCK
                resp_q.push(0x00);
                multi_rd = true;
                multi_lba = arg;
                push_lba_block(multi_lba++);
                break;
            case 24: // WRITE_BLOCK
                resp_q.push(0x00);
                wr_data_mode = true; wr_multi = false; wr_lba = arg; wr_idx = 0;
                break;
            case 25: // WRITE_MULTIPLE_BLOCK
                resp_q.push(0x00);
                wr_data_mode = true; wr_multi = true; wr_lba = arg; wr_idx = 0;
                break;
            default: resp_q.push(r1); break;
        }
    }

    void tick(bool cs_n, bool sclk, bool mosi) {
        if (cs_n) {
            bit_cnt = 0; miso = true; prev_clk = sclk;
            cmd_pos = 0; multi_rd = false; wr_data_mode = false; wr_multi = false;
            tx_sh = 0xFF;
            while (!resp_q.empty()) resp_q.pop();
            return;
        }
        bool rise = (!prev_clk && sclk);
        bool fall = ( prev_clk && !sclk);
        prev_clk = sclk;
        if (rise) {
            rx_sh = (uint8_t)((rx_sh << 1) | (mosi ? 1 : 0));
            bit_cnt++;
            if (bit_cnt == 8) {
                bit_cnt = 0;
                handle_byte(rx_sh);
            }
        }
        if (fall) {
            if (bit_cnt == 0) {
                if (resp_q.empty() && multi_rd) push_lba_block(multi_lba++);
                if (!resp_q.empty()) { tx_sh = resp_q.front(); resp_q.pop(); }
                else tx_sh = 0xFF;
            }
            miso = (tx_sh & 0x80) != 0;
            tx_sh <<= 1;
        }
    }
};

// -----------------------------------------------------------------------------
// 4. UART0 Bit-Level Decoder / Injector (115200 bps default @ SYS_CLK)
// -----------------------------------------------------------------------------
struct UartTerm {
    int clks_per_bit;
    int rx_state = 0, rx_cnt = 0, rx_bit = 0;
    uint8_t rx_sh = 0;
    std::string log;

    std::queue<uint8_t> tx_q;
    int tx_state = 0, tx_cnt = 0, tx_bit = 0;
    uint16_t tx_sh = 0x3FF;
    bool tx_pin = true;

    UartTerm(int cpb) : clks_per_bit(cpb) {}

    void tick(bool dut_tx) {
        // Decode DUT TX
        if (rx_state == 0) {
            if (!dut_tx) { rx_state = 1; rx_cnt = clks_per_bit / 2; rx_bit = 0; }
        } else if (--rx_cnt <= 0) {
            if (rx_state == 1) {
                rx_state = 2; rx_cnt = clks_per_bit;
            } else if (rx_bit < 8) {
                rx_sh = (uint8_t)((rx_sh >> 1) | (dut_tx ? 0x80 : 0));
                rx_bit++; rx_cnt = clks_per_bit;
            } else {
                rx_state = 0;
                char ch = (char)rx_sh;
                log.push_back(ch);
                std::putchar(ch);
                std::fflush(stdout);
            }
        }
        // Drive DUT RX
        if (tx_state == 0) {
            tx_pin = true;
            if (!tx_q.empty()) {
                uint8_t b = tx_q.front(); tx_q.pop();
                tx_sh = (uint16_t)((1u << 9) | ((uint16_t)b << 1) | 0u);
                tx_state = 1; tx_bit = 0; tx_cnt = clks_per_bit;
                tx_pin = false;
            }
        } else if (--tx_cnt <= 0) {
            tx_sh >>= 1;
            tx_bit++;
            if (tx_bit >= 10) { tx_state = 0; tx_pin = true; }
            else { tx_pin = (tx_sh & 1) != 0; tx_cnt = clks_per_bit; }
        }
    }
};

// -----------------------------------------------------------------------------
// 5. Dual-Display Virtual Frame Grabbers (HDMI 640x480 + ST7789 240x135)
// -----------------------------------------------------------------------------
struct HdmiGrabber {
    std::vector<uint8_t> rgb;
    int px = 0;
    bool prev_vs = true;
    int frames = 0;
    HdmiGrabber() : rgb(640 * 480 * 3, 0) {}
    void tick(bool vs, bool de, uint8_t r, uint8_t g, uint8_t b) {
        if (prev_vs && !vs) {
            if (px > 100000) frames++;
            px = 0;
        }
        prev_vs = vs;
        if (de && px < 640 * 480) {
            rgb[px * 3 + 0] = r; rgb[px * 3 + 1] = g; rgb[px * 3 + 2] = b;
            px++;
        }
    }
    void save_ppm(const std::string& path) {
        std::ofstream ofs(path, std::ios::binary);
        ofs << "P6\n640 480\n255\n";
        ofs.write(reinterpret_cast<const char*>(rgb.data()), rgb.size());
    }
};

struct IpsGrabber {
    std::vector<uint8_t> rgb;
    bool prev_clk = false;
    int bit = 0;
    uint8_t sh = 0;
    bool in_ramwr = false;
    int byte_cnt = 0;
    uint8_t hi_byte = 0;
    int frames = 0;
    IpsGrabber() : rgb(240 * 135 * 3, 0) {}
    void tick(bool cs_n, bool sclk, bool mosi, bool dc) {
        if (cs_n) { bit = 0; prev_clk = sclk; return; }
        bool rise = (!prev_clk && sclk);
        prev_clk = sclk;
        if (rise) {
            sh = (uint8_t)((sh << 1) | (mosi ? 1 : 0));
            if (++bit == 8) {
                bit = 0;
                if (!dc) {
                    if (sh == 0x2C) { in_ramwr = true; byte_cnt = 0; }
                    else in_ramwr = false;
                } else if (in_ramwr) {
                    if ((byte_cnt & 1) == 0) {
                        hi_byte = sh;
                    } else {
                        uint16_t p565 = (uint16_t)((hi_byte << 8) | sh);
                        int p = byte_cnt / 2;
                        if (p < 240 * 135) {
                            rgb[p * 3 + 0] = (uint8_t)(((p565 >> 11) & 0x1F) << 3);
                            rgb[p * 3 + 1] = (uint8_t)(((p565 >> 5)  & 0x3F) << 2);
                            rgb[p * 3 + 2] = (uint8_t)((p565 & 0x1F) << 3);
                        }
                        if (p == 240 * 135 - 1) { frames++; in_ramwr = false; }
                    }
                    byte_cnt++;
                }
            }
        }
    }
    void save_ppm(const std::string& path) {
        std::ofstream ofs(path, std::ios::binary);
        ofs << "P6\n240 135\n255\n";
        ofs.write(reinterpret_cast<const char*>(rgb.data()), rgb.size());
    }
};

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    std::string flash_path, sd_path, hdmi_ppm, ips_ppm, expect_str;
    uint64_t max_cycles = 5000000;
    bool boot_dl = false;
    bool ext_ram = true;
    int  sys_hz  = 36000000;

    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "--flash" && i + 1 < argc) flash_path = argv[++i];
        else if (a == "--sd" && i + 1 < argc) sd_path = argv[++i];
        else if (a == "--hdmi-ppm" && i + 1 < argc) hdmi_ppm = argv[++i];
        else if (a == "--ips-ppm" && i + 1 < argc) ips_ppm = argv[++i];
        else if (a == "--expect" && i + 1 < argc) expect_str = argv[++i];
        else if (a == "--max-cycles" && i + 1 < argc) max_cycles = std::stoull(argv[++i]);
        else if (a == "--sys-hz" && i + 1 < argc) sys_hz = std::stoi(argv[++i]);
        else if (a == "--boot-dl") boot_dl = true;
        else if (a == "--no-ext-ram") ext_ram = false;
    }

    auto* dut = new Vzeprv_soc;
    FlashModel flash;
    if (!flash_path.empty()) flash.load_bin(flash_path, 0);
    ExtQpiPsramModel qpsram(ext_ram);
    SdSpiModel sd;
    sd.load_img(sd_path);

    // 8 MB Internal SiP PSRAM behavioral model (Gowin PSRAM_HS 64-bit 4-beat burst)
    std::vector<uint8_t> int_psram(8 * 1024 * 1024, 0);
    int  ps_rd_wait = 0, ps_rd_beat = 0;
    uint32_t ps_rd_addr = 0;
    int  ps_wr_beat = -1;
    uint32_t ps_wr_addr = 0;

    int uart_div = (sys_hz + (16 * 115200) / 2) / (16 * 115200);
    UartTerm uart(uart_div * 16);
    HdmiGrabber hdmi;
    IpsGrabber  ips;

    // Reset
    dut->sys_rst_n = 0; dut->pix_rst_n = 0;
    dut->boot_dl_n_i = boot_dl ? 0 : 1;
    dut->uart0_rx_i = 1;
    dut->flash_io0_i = 1; dut->flash_io1_i = 1;
    dut->sd_miso_i = 1;
    dut->gpio_in_i = 0; dut->cap_in_i = 0;
    dut->psram_init_calib_i = 1;
    dut->psram_cmd_rdy_i    = 1;
    dut->psram_rd_data_i = 0; dut->psram_rd_data_valid_i = 0;
    dut->qpsram_io_i = 0xFF;
    dut->jtag_tck_i = 0; dut->jtag_tdi_i = 0; dut->jtag_shift_i = 0;
    dut->jtag_capture_i = 0; dut->jtag_update_i = 0;
    dut->jtag_sel_er1_i = 0; dut->jtag_sel_er2_i = 0;

    for (int i = 0; i < 16; i++) {
        dut->sys_clk = 0; dut->pix_clk = 0; dut->eval();
        dut->sys_clk = 1; dut->pix_clk = 1; dut->eval();
    }
    dut->sys_rst_n = 1; dut->pix_rst_n = 1;

    uint64_t instret = 0, last_instret = 0, stall_cyc = 0;
    bool matched = false, reported_stall = false;

    for (uint64_t c = 0; c < max_cycles; c++) {
        // Drive 25.2 MHz pix_clk ~ every 2 sys_clk ticks
        bool pix_edge = ((c & 1) == 0);

        dut->sys_clk = 0;
        if (pix_edge) dut->pix_clk = 0;
        dut->uart0_rx_i  = uart.tx_pin ? 1 : 0;
        dut->flash_io0_i = dut->flash_io0_oe ? dut->flash_io0_o : flash.io0_out;
        dut->flash_io1_i = flash.io1_out;
        dut->sd_miso_i   = sd.miso ? 1 : 0;
        dut->qpsram_io_i = (uint8_t)((dut->qpsram_io_o & dut->qpsram_io_oe) | (qpsram.io_out & ~dut->qpsram_io_oe));

        // Drive Internal PSRAM_HS read return
        if (ps_rd_wait > 0) {
            ps_rd_wait--;
            dut->psram_rd_data_valid_i = 0;
        } else if (ps_rd_beat > 0) {
            uint64_t qw = 0;
            uint32_t ba = (ps_rd_addr & 0x7FFFFFu);
            std::memcpy(&qw, int_psram.data() + ba, 8);
            dut->psram_rd_data_i       = qw;
            dut->psram_rd_data_valid_i = 1;
            ps_rd_addr += 8;
            ps_rd_beat--;
        } else {
            dut->psram_rd_data_valid_i = 0;
        }
        dut->eval();

        // Sample PSRAM_HS write/cmd on rising sys_clk
        bool p_cmd_en = dut->psram_cmd_en_o;
        bool p_cmd    = dut->psram_cmd_o;
        uint32_t p_addr_b = ((uint32_t)dut->psram_addr_o << 2) & 0x7FFFFFu;
        uint64_t p_wdata  = dut->psram_wr_data_o;
        uint8_t  p_mask   = dut->psram_data_mask_o;

        dut->sys_clk = 1;
        if (pix_edge) dut->pix_clk = 1;
        dut->eval();

        instret += dut->perf_retire_o;
        if (c > 0 && (c % 200000000ULL) == 0) {
            auto* r = dut->rootp;
            std::fprintf(stderr,
                "\n[tb_soc @ cyc=%lluM inst=%llu] pc=0x%08x priv=%d satp=0x%08x\n",
                (unsigned long long)(c / 1000000ULL), (unsigned long long)instret,
                r->zeprv_soc__DOT__u_core__DOT__ex0_pc,
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__priv_r,
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__satp);
        }
        if (instret != last_instret) { last_instret = instret; stall_cyc = 0; }
        else if (++stall_cyc == 200000 && !reported_stall) {
            reported_stall = true;
            auto* r = dut->rootp;
            std::fprintf(stderr,
                "\n[tb_soc STALL @ cyc=%llu instret=%llu] pc=0x%08x ex0_pc=0x%08x priv=%d satp=0x%08x\n"
                "  ra=0x%08x sp=0x%08x a0=0x%08x a1=0x%08x s0=0x%08x\n"
                "  mcause=%d:%u mepc=0x%08x mtval=0x%08x mtvec=0x%08x sepc=0x%08x stval=0x%08x stvec=0x%08x\n"
                "  bus(req=%d we=%d len=%d) xbar(st=%d m=%d s=%d) psram_int(st=%d) dma(st=%d) qpsram(st=%d)\n",
                (unsigned long long)c, (unsigned long long)instret,
                r->zeprv_soc__DOT__u_core__DOT__fetch_pc,
                r->zeprv_soc__DOT__u_core__DOT__ex0_pc,
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__priv_r,
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__satp,
                r->zeprv_soc__DOT__u_core__DOT__u_rf__DOT__regs_b0[1],
                r->zeprv_soc__DOT__u_core__DOT__u_rf__DOT__regs_b0[2],
                r->zeprv_soc__DOT__u_core__DOT__u_rf__DOT__regs_b0[10],
                r->zeprv_soc__DOT__u_core__DOT__u_rf__DOT__regs_b0[11],
                r->zeprv_soc__DOT__u_core__DOT__u_rf__DOT__regs_b0[8],
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__mcause_irq,
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__mcause_code,
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__cold_csr[8],
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__cold_csr[2],
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__cold_csr[6],
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__cold_csr[9],
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__cold_csr[3],
                r->zeprv_soc__DOT__u_core__DOT__u_csr__DOT__cold_csr[7],
                r->zeprv_soc__DOT__c_bus_req, r->zeprv_soc__DOT__c_bus_we,
                r->zeprv_soc__DOT__c_bus_len,
                r->zeprv_soc__DOT__u_axi_xbar__DOT__st,
                r->zeprv_soc__DOT__u_axi_xbar__DOT__cur_m,
                r->zeprv_soc__DOT__u_axi_xbar__DOT__cur_s,
                r->zeprv_soc__DOT__u_psram_int__DOT__st,
                r->zeprv_soc__DOT__u_dma__DOT__st,
                r->zeprv_soc__DOT__g_ext_psram__DOT__u_psram_ext__DOT__st);
        }

        if (p_cmd_en) {
            if (p_cmd) {
                // Write beat 0 arrives on same cycle as cmd_en!
                for (int b = 0; b < 8; b++)
                    if (!((p_mask >> b) & 1)) int_psram[(p_addr_b + b) & 0x7FFFFFu] = (uint8_t)(p_wdata >> (8 * b));
                ps_wr_addr = p_addr_b + 8;
                ps_wr_beat = 3;
            } else {
                ps_rd_addr = p_addr_b;
                ps_rd_wait = 4; // Realistic SiP PSRAM burst latency
                ps_rd_beat = 4;
            }
        } else if (ps_wr_beat > 0) {
            for (int b = 0; b < 8; b++)
                if (!((p_mask >> b) & 1)) int_psram[(ps_wr_addr + b) & 0x7FFFFFu] = (uint8_t)(p_wdata >> (8 * b));
            ps_wr_addr += 8;
            ps_wr_beat--;
        }

        // Tick external peripheral models
        flash.tick(dut->flash_cs_n_o, dut->flash_sclk_o, dut->flash_io0_o, dut->flash_io0_oe);
        qpsram.tick(dut->qpsram_ce0_n_o, dut->qpsram_ce1_n_o, dut->qpsram_clk_o, dut->qpsram_io_o, dut->qpsram_io_oe);
        sd.tick(dut->sd_cs_n_o, dut->sd_sclk_o, dut->sd_mosi_o);
        uart.tick(dut->uart0_tx_o);
        ips.tick(dut->lcd_cs_n_o, dut->lcd_clk_o, dut->lcd_mosi_o, dut->lcd_dc_o);
        if (pix_edge) hdmi.tick(dut->vid_vsync_o, dut->vid_de_o, dut->vid_r_o, dut->vid_g_o, dut->vid_b_o);

        if (!expect_str.empty() && uart.log.find(expect_str) != std::string::npos) {
            if (!matched) {
                matched = true;
                // Reset frame counters so we capture fresh post-boot frames!
                hdmi.frames = 0;
                ips.frames  = 0;
            }
            if (hdmi_ppm.empty() && ips_ppm.empty()) break;
            if ((hdmi_ppm.empty() || hdmi.frames >= 1) && (ips_ppm.empty() || ips.frames >= 1)) break;
        }
    }

    if (!hdmi_ppm.empty()) {
        hdmi.save_ppm(hdmi_ppm);
        std::cout << "\n[tb_soc] Saved HDMI frame (" << hdmi.frames << " full) -> " << hdmi_ppm << "\n";
    }
    if (!ips_ppm.empty()) {
        ips.save_ppm(ips_ppm);
        std::cout << "[tb_soc] Saved IPS frame (" << ips.frames << " full) -> " << ips_ppm << "\n";
    }
    std::cout << "\n[tb_soc] Done: instret=" << instret << " hdmi_frames=" << hdmi.frames
              << " ips_frames=" << ips.frames << "\n";

    delete dut;
    if (!expect_str.empty() && !matched) {
        std::cerr << "[tb_soc] FAIL: expected string '" << expect_str << "' not seen on UART0!\n";
        return 1;
    }
    return 0;
}
