# ZEP-RV32 Automated PPA Optimization Dashboard

Target Device: `GW1NR-LV9QN88PC6/I5` (`GW1NR-9C`: 8640 LUT4, 6480 FF, 26 BSRAM, 20 DSP)

| Iter | Timestamp | Tag | LUT4 | LUT% | FF | BSRAM | DSP | PLL | WNS (ns) | WHS (ns) | Viol | Gate |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| 1 | 2026-12-29 23:42:08 | `phase0` | 769 | 8.9% | 316 | 0/26 | 0/20 | 2/2 | 6.66 | 0.53 | 0/0 | **PASS** |
| 2 | 2026-12-29 23:59:01 | `phase0_ips_fix` | 854 | 9.88% | 325 | 1/26 | 0/20 | 2/2 | 6.29 | 0.53 | 0/0 | **PASS** |
| 3 | 2026-12-30 00:04:31 | `phase0_ips_24mhz` | 887 | 10.27% | 324 | 1/26 | 0/20 | 2/2 | 6.382 | 0.558 | 0/0 | **PASS** |

## Latest Clock Domain Summary

| Clock | Required (MHz) | Achieved Fmax (MHz) | Logic Levels |
| :--- | :---: | :---: | :---: |
| `xtal_27m` | 27.0 | 223.88 | 3 |
| `clk_48m` | 48.0 | 69.197 | 7 |
| `clk_pix` | 25.2 | 48.67 | 12 |

## Top Critical Setup Paths

| # | Slack (ns) | Startpoint | Endpoint |
| :---: | :---: | :--- | :--- |
| 1 | 6.382 | `u_st7789/dly_cnt_8_s1` | `u_st7789/dly_cnt_18_s1` |
| 2 | 6.476 | `u_st7789/frame_seq_3_s0` | `u_st7789/shreg_6_s1` |
| 3 | 6.502 | `u_st7789/frame_seq_3_s0` | `u_st7789/shreg_1_s1` |
| 4 | 6.616 | `u_st7789/dly_cnt_8_s1` | `u_st7789/dly_cnt_7_s1` |
| 5 | 6.823 | `u_st7789/frame_seq_3_s0` | `u_st7789/shreg_7_s1` |
