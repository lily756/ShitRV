# ZEP-RV32 Sweet-Spot DSE Pareto Report (`GW1NR-LV9QN88PC6/I5`)

| Config | Fit | LUT4 (%) | FF | BSRAM | DSP | WNS (ns) | Fmax (MHz) | CoreMark IPC | ILP IPC | XIP/RAM | I$ / D$ Hit | **Eff. MIPS (IPC×Fmax)** |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| M1+NoBTB@48M **★** | PASS | 6043 (69.9%) | 2013 | 10/26 | 2/20 | -7.595 | **35.17** | 0.527 | 0.783 | 101.7% | 99.94% / 97.50% | **18.54** |
| M1+BTB@40M | PASS | 6328 (73.2%) | 2145 | 12/26 | 2/20 | -4.855 | **33.49** | 0.672 | 0.875 | 102.7% | 99.93% / 97.50% | **22.51** |
| M1+BTB@48M | PASS | 6328 (73.2%) | 2145 | 12/26 | 2/20 | -8.053 | **34.62** | 0.672 | 0.875 | 102.7% | 99.93% / 97.50% | **23.26** |
| M2+BTB@40M | OVERFLOW | >8640 | - | - | - | - | - | 0.736 | 1.039 | 103.4% | 99.88% / 97.50% | - |

**Selected Sweet-Spot Champion**: `M1+NoBTB@48M` — **18.54 Effective MIPS** (`IPC=0.527` × `Fmax=35.17 MHz`), occupying **6043 LUT4 (69.9%)** and **10/26 BSRAM**, leaving ample room for AXI4+APB3 + PSRAM + XIP + Dual-Display SoC.
