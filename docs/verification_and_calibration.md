# Verification & Empirical Calibration

[← Back to README](../README.md)

The project implements a multi-stage verification and system identification pipeline (`main.py`) that bridges empirical turbomachinery data, 64-bit continuous floating-point math, bit-true $Q16.16$ fixed-point arithmetic, cycle-accurate Cocotb hardware co-simulation, and Vivado Static Timing Analysis (STA).

---

## 1. Empirical SR-30 System Identification (`make calibrate`)

Thermodynamic transfer gains are identified directly from 15 steady-state operating points recorded on an SR-30 micro-turbojet (`data/sr30_benchmark.csv`) using decoupled **Ordinary Least Squares (OLS)** regression (`scripts/calibrate_gains.py`):

* **Spool Speed ($K_N$):** 1D OLS through the origin ($N = K_N \cdot W_f$).
* **Compressor Pressure ($K_P$):** 1D OLS through the origin on gauge pressure rise ($P - P_{\text{amb}} = K_P \cdot N^2$).
* **Exhaust Gas Temperature ($K_{\text{heat}}, K_{\text{cool}}, T_{\text{comb-base}}$):** Constrained 1D OLS with an active combustion intercept ($T - T_{\text{amb}} = T_{\text{comb-base}} + K_{\text{heat}} \cdot (W_f - r \cdot N)$), using the aerodynamic cooling ratio ($r = K_{\text{cool}} / K_{\text{heat}} = 0.40$, configured centrally under `[calibration]` in `config.toml`) to resolve steady-state collinearity between $W_f$ and $N$.

### Calibration Results
| Parameter | Symbol | Identified Value | Quantized ($Q16.16$) | Fit ($R^2$) | Residual RMSE |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Spool Speed Gain** | $K_N$ | `1.0000` | `65,536` LSBs | `1.0000` | `0.0000 %` |
| **Compressor Pressure Gain** | $K_P$ | `0.0171` | `1,119` LSBs | `0.9597` | `7.4728 kPa` |
| **Combustion Heat Gain** | $K_{\text{heat}}$ | `3.4645` | `227,052` LSBs | `0.7939` | `13.1552 °C` |
| **Mass-Airflow Cooling Gain** | $K_{\text{cool}}$ | `1.3858` | `90,821` LSBs | `0.7939` | `13.1552 °C` |
| **Combustion Base Temp.** | $T_{\text{comb-base}}$ | `295.563 °C` | `19,369,951` LSBs | — | — |

*(Note: For EGT, an RMSE of $13.16^\circ\text{C}$ across a $\sim 460^\circ\text{C}$ gas path represents a $\approx 2.8\%$ relative physical error, matching typical K-type thermocouple tolerances while preserving a 1st-order hardware datapath.)*

---

## 2. Software Golden Reference & Quantization Analysis

`main.py` executes both the continuous 64-bit floating-point model (`AircraftEngineSimulatorFloating`) and the bit-true $Q16.16$ fixed-point model (`AircraftEngineSimulatorFixedPoint`) over a 20-second mission profile ($10 \rightarrow 90 \rightarrow 10\text{ kg/h}$), evaluating numerical degradation via `MetricsCalculator` (`scripts/calculate_metrics.py`):

| State Variable | MAE | RMSE | $R^2$ | SQNR |
| :--- | :---: | :---: | :---: | :---: |
| **Fuel Flow ($W_f$)** | `0.0000 kg/h` | `0.0000 kg/h` | `1.0000` | `inf dB` |
| **Rotational Speed ($N$)** | `0.0636 %` | `0.0982 %` | `1.0000` | `57.90 dB` |
| **Compressor Pressure ($P$)** | `0.1372 kPa` | `0.2102 kPa` | `1.0000` | `59.95 dB` |
| **Exhaust Gas Temp. ($EGT$)** | `0.0725 °C` | `0.1050 °C` | `1.0000` | `72.96 dB` |

The bit-true fixed-point trace is exported to `software_results.csv` as the golden reference for RTL co-simulation.

---

## 3. Hardware Co-Simulation (Cocotb & Icarus Verilog)

The Cocotb testbench (`tb/test_engine.py`) drives the synthesizable RTL (`aircraft_engine_simulator_top.v`) over a 32-bit AXI4-Lite master bus (`cocotbext-axi`) across three automated test cases (`TESTS=3 PASS=3 FAIL=0`):

1. **`test_engine_smoke`:** Verifies synchronous reset, `ADDR_STATUS` health (`0`), `ADDR_FUEL_FLOW_COMMAND` write/read loopback, and basic Euler integration telemetry.
2. **`test_engine_golden_reference`:** Steps through all 20,001 discrete time steps from `software_results.csv`, asserting cycle-accurate, bit-true hardware-vs-software equality ($\le 4\text{ LSBs}$ tolerance) across Speed, Pressure, EGT, and Status.
3. **`test_engine_compressor_stall_test`:** Commands $90\text{ kg/h}$ fuel flow, injects `fault_compressor_stall` via `ADDR_FAULT_INJECTION` (`0x18`), and asserts that thermal runaway crosses $600^\circ\text{C}$ and latches `is_engine_broken = 1`.

---

## 4. Automated Vivado Synthesis & Timing Sweeps

`scripts/run_synthesis.py` automates AMD/Xilinx Vivado in Out-of-Context (OOC) batch mode (`scripts/synth.tcl`) targeting `xc7a35tcpg236-1` (Artix-7):

* **Single Target Run (`make synth`):** Synthesizes, places, and routes the design at `synth_target_period`, sanitizes local hostnames/paths from `utilization.rpt` and `timing.rpt`, and updates the benchmark table in `README.md`.
* **Binary Search Frequency Sweep (`make sweep`):** Iteratively narrows the clock period bounds until Worst Negative Slack (WNS) $\ge 0.000\text{ ns}$ within $0.100\text{ ns}$ resolution to determine $F_{\text{max}}$.