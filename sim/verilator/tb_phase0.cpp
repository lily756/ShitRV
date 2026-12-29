#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "Vzeprv_phase0_top.h"
#include "verilated.h"

static constexpr int HDMI_W = 640;
static constexpr int HDMI_H = 480;
static constexpr int IPS_W  = 240;
static constexpr int IPS_H  = 135;

struct UartBitBanger {
    int div;
    // TX to DUT (rx pin)
    std::string tx_queue;
    int tx_idx = 0;
    int tx_bit = -1;
    int tx_cnt = 0;
    uint16_t tx_shreg = 0x3FF;
    uint8_t drive_rx = 1;

    // RX from DUT (tx pin)
    int rx_state = 0; // 0=idle, 1=start, 2=data, 3=stop
    int rx_cnt = 0;
    int rx_bit = 0;
    uint8_t rx_shreg = 0;
    std::string received;

    explicit UartBitBanger(int d) : div(d) {}

    void tick(uint8_t dut_tx) {
        // Drive DUT RX
        if (tx_bit < 0) {
            drive_rx = 1;
            if (tx_idx < (int)tx_queue.size()) {
                uint8_t ch = (uint8_t)tx_queue[tx_idx++];
                tx_shreg = (1u << 9) | ((uint16_t)ch << 1) | 0u;
                tx_bit = 0;
                tx_cnt = 0;
            }
        } else {
            drive_rx = tx_shreg & 1u;
            if (++tx_cnt >= div) {
                tx_cnt = 0;
                tx_shreg >>= 1;
                if (++tx_bit >= 10) tx_bit = -1;
            }
        }

        // Sample DUT TX
        switch (rx_state) {
            case 0:
                if (dut_tx == 0) { rx_state = 1; rx_cnt = 0; }
                break;
            case 1:
                if (++rx_cnt >= div / 2) {
                    rx_cnt = 0;
                    if (dut_tx == 0) { rx_state = 2; rx_bit = 0; rx_shreg = 0; }
                    else rx_state = 0;
                }
                break;
            case 2:
                if (++rx_cnt >= div) {
                    rx_cnt = 0;
                    rx_shreg = (rx_shreg >> 1) | ((dut_tx & 1u) << 7);
                    if (++rx_bit >= 8) rx_state = 3;
                }
                break;
            case 3:
                if (++rx_cnt >= div) {
                    if (dut_tx == 1) received.push_back((char)rx_shreg);
                    rx_state = 0;
                }
                break;
        }
    }
};

static bool write_ppm(const std::string& path, int w, int h, const std::vector<uint8_t>& rgb) {
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs) return false;
    ofs << "P6\n" << w << " " << h << "\n255\n";
    ofs.write(reinterpret_cast<const char*>(rgb.data()), (std::streamsize)rgb.size());
    return ofs.good();
}

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    auto* dut = new Vzeprv_phase0_top;

    auto step_clk = [&](int half_steps = 1) {
        for (int i = 0; i < half_steps; ++i) {
            dut->xtal_27m = 0; dut->eval();
            dut->xtal_27m = 1; dut->eval();
        }
    };

    // --- Test 1: Force-Download Pin S2 Latch + UART Uppercase Echo ---
    dut->btn_s1_n = 0;
    dut->btn_s2_n = 0; // Hold Force-Download S2 during reset!
    dut->ext_boot_dl_n = 1;
    dut->uart0_rx = 1;
    step_clk(20);
    dut->btn_s1_n = 1;
    // Wait until POR + PLL lock + latch
    for (int i = 0; i < 400; ++i) step_clk(1);
    dut->btn_s2_n = 1; // Release S2

    if (((dut->led_n >> 2) & 1) != 0) {
        std::cerr << "[FAIL] Force-Download LED[2] was not latched active-low!\n";
        return 1;
    }

    // UART runs on clk_48m (which in sim = xtal_27m / 6 because CLKOUTD3 toggles every 3 cycles)
    // Wait: let's measure clk_48m edges directly!
    UartBitBanger uart(48000000 / 3000000); // DIV = 16
    uart.tx_queue = "zep0!";
    uint8_t prev_clk48 = 0;

    // --- Capture HDMI (640x480) & ST7789 IPS (135x240) simultaneously! ---
    std::vector<uint8_t> hdmi_fb(HDMI_W * HDMI_H * 3, 0);
    std::vector<uint8_t> ips_fb(IPS_W * IPS_H * 3, 0);

    bool hdmi_done = false;
    int  hdmi_px_cnt = 0;
    uint8_t prev_clkpix = 0;
    bool hdmi_started = false;
    uint8_t prev_vs = 1;

    // ST7789 SPI Wire Decoder
    uint8_t prev_lcd_clk = 0;
    uint8_t spi_byte = 0;
    int     spi_bit_cnt = 0;
    bool    in_ramwr = false;
    int     ips_byte_cnt = 0;
    uint8_t ips_hi = 0;
    bool    ips_done = false;
    uint64_t ips_start_clk48 = 0, ips_end_clk48 = 0, clk48_ticks = 0;

    const uint64_t MAX_CYCLES = 8'000'000;

    for (uint64_t cyc = 0; cyc < MAX_CYCLES; ++cyc) {
        for (int edge = 0; edge < 2; ++edge) {
            dut->xtal_27m = edge;
            dut->uart0_rx = uart.drive_rx;
            dut->eval();

            // Sample on rising edge of clk_48m
            uint8_t cur_clk48 = dut->sim_clk_48m;
            if (!prev_clk48 && cur_clk48) {
                clk48_ticks++;
                uart.tick(dut->uart0_tx);
            }
            prev_clk48 = cur_clk48;

            // Sample HDMI pixels on rising edge of clk_pix
            uint8_t cur_clkpix = dut->sim_clk_pix;
            if (!prev_clkpix && cur_clkpix && !hdmi_done) {
                uint8_t vs = dut->sim_hdmi_vs;
                uint8_t de = dut->sim_hdmi_de;
                if (!hdmi_started && prev_vs == 0 && vs == 1) {
                    hdmi_started = true;
                    hdmi_px_cnt = 0;
                }
                if (hdmi_started && de) {
                    if (hdmi_px_cnt < HDMI_W * HDMI_H) {
                        hdmi_fb[hdmi_px_cnt * 3 + 0] = dut->sim_hdmi_r;
                        hdmi_fb[hdmi_px_cnt * 3 + 1] = dut->sim_hdmi_g;
                        hdmi_fb[hdmi_px_cnt * 3 + 2] = dut->sim_hdmi_b;
                    }
                    hdmi_px_cnt++;
                    if (hdmi_px_cnt >= HDMI_W * HDMI_H) hdmi_done = true;
                }
                prev_vs = vs;
            }
            prev_clkpix = cur_clkpix;

            // Decode physical ST7789 SPI pins on rising edge of lcd_clk!
            uint8_t cur_lclk = dut->lcd_clk;
            if (dut->lcd_cs_n) {
                spi_bit_cnt = 0;
                if (in_ramwr && ips_byte_cnt >= IPS_W * IPS_H * 2) {
                    ips_done = true;
                    ips_end_clk48 = clk48_ticks;
                    in_ramwr = false;
                }
            } else if (!prev_lcd_clk && cur_lclk && !ips_done) {
                spi_byte = (uint8_t)((spi_byte << 1) | (dut->lcd_mosi & 1u));
                if (++spi_bit_cnt == 8) {
                    spi_bit_cnt = 0;
                    if (dut->lcd_dc == 0) {
                        if (spi_byte == 0x2C) {
                            in_ramwr = true;
                            ips_byte_cnt = 0;
                            ips_start_clk48 = clk48_ticks;
                        } else {
                            in_ramwr = false;
                        }
                    } else if (in_ramwr) {
                        if ((ips_byte_cnt & 1) == 0) {
                            ips_hi = spi_byte;
                        } else {
                            int px = ips_byte_cnt / 2;
                            if (px < IPS_W * IPS_H) {
                                uint16_t rgb565 = ((uint16_t)ips_hi << 8) | spi_byte;
                                ips_fb[px * 3 + 0] = (uint8_t)(((rgb565 >> 11) & 0x1F) << 3);
                                ips_fb[px * 3 + 1] = (uint8_t)(((rgb565 >> 5)  & 0x3F) << 2);
                                ips_fb[px * 3 + 2] = (uint8_t)(( rgb565        & 0x1F) << 3);
                            }
                        }
                        ips_byte_cnt++;
                        if (ips_byte_cnt >= IPS_W * IPS_H * 2) {
                            ips_done = true;
                            ips_end_clk48 = clk48_ticks;
                        }
                    }
                }
            }
            prev_lcd_clk = cur_lclk;
        }
        if (hdmi_done && ips_done && uart.received.size() >= 5) break;
    }

    // Verify all Phase 0 assertions
    bool ok = true;
    std::cout << "[UART] Sent 'zep0!' (Force-DL active), Received: '" << uart.received << "'\n";
    if (uart.received != "ZEP0!") {
        std::cerr << "[FAIL] Expected uppercase echo 'ZEP0!' under Force-Download latch!\n";
        ok = false;
    }

    if (!hdmi_done) {
        std::cerr << "[FAIL] HDMI frame incomplete (" << hdmi_px_cnt << " pixels)\n";
        ok = false;
    } else {
        write_ppm("sim/out/hdmi_frame.ppm", HDMI_W, HDMI_H, hdmi_fb);
        std::cout << "[HDMI] Captured 640x480 frame -> sim/out/hdmi_frame.ppm\n";
    }

    if (!ips_done) {
        std::cerr << "[FAIL] ST7789 IPS frame incomplete (" << ips_byte_cnt << " bytes)\n";
        ok = false;
    } else {
        write_ppm("sim/out/ips_frame.ppm", IPS_W, IPS_H, ips_fb);
        double frame_ms = (double)(ips_end_clk48 - ips_start_clk48) / 48000.0;
        std::cout << "[IPS ] Captured 135x240 RGB565 frame (" << ips_byte_cnt
                  << " bytes) in " << (ips_end_clk48 - ips_start_clk48)
                  << " cycles @ 48 MHz (" << frame_ms << " ms -> max "
                  << (1000.0 / frame_ms) << " fps) -> sim/out/ips_frame.ppm\n";
        if (frame_ms > 33.4) {
            std::cerr << "[FAIL] IPS frame transfer exceeded 33.4 ms (30 fps budget)!\n";
            ok = false;
        }
    }

    delete dut;
    if (!ok) return 1;
    std::cout << "[PASS] Phase 0 Verilator Bring-Up Verification SUCCEEDED!\n";
    return 0;
}
