# Real-Time Jet Engine Simulator on FPGA (Hardware-in-the-Loop Emulation)

![CI Status](https://github.com/SarpArslan77/fpga-jet-engine-simulator/actions/workflows/ci.yml/badge.svg)
![Ruff Status](https://github.com/SarpArslan77/fpga-jet-engine-simulator/actions/workflows/ruff.yml/badge.svg)
![Verible Status](https://github.com/SarpArslan77/fpga-jet-engine-simulator/actions/workflows/verible.yml/badge.svg)
![Verilator Status](https://github.com/SarpArslan77/fpga-jet-engine-simulator/actions/workflows/verilator.yml/badge.svg)
![Mypy Status](https://github.com/SarpArslan77/fpga-jet-engine-simulator/actions/workflows/mypy.yml/badge.svg)

This project implements a synthesizable, real-time mathematical model of a single-spool turbojet engine designed for **Hardware-in-the-Loop (HIL) emulation** (*Echtzeitsimulation*) on an FPGA. By solving thermodynamic and mechanical differential equations directly in hardware at discrete time steps ($dt = 1\text{ ms}$), the simulator acts as an exact digital twin to verify Engine Control Units (ECUs) without physical engine test cells.

The engine dynamics track key physical states (**Rotational Speed ($N$)**, **Compressor Outlet Pressure ($P$)**, and **Exhaust Gas Temperature ($EGT$)**), driven by the control input **Fuel Flow ($W_f$)**.

---

## Key Engineering Highlights

* **Physics-Based Dynamics:** Solves the continuous-time nonlinear differential equations of the engine using first-order forward Euler integration ($dt = 1\text{ ms}$) with an active combustion flameholding baseline ($T_{\text{comb-base}}$).
* **Empirical System Identification:** Calibrated against experimental SR-30 micro-turbojet testbed data via Ordinary Least Squares (OLS) regression (`make calibrate`).
* **Fixed-Point Arithmetic (*Festkomma-Arithmetik*):** Custom $Q16.16$ bit-true implementation with zero hardware dividers; division operations are replaced with pre-scaled fractional constants to conserve DSP slices and maximize clock frequencies.
* **Deterministic Safety Clamping & FSM:** Hardware saturation logic prevents two's-complement wrap-around overflow, while a 4-state supervisory FSM (`IDLE`, `RUNNING`, `EMERGENCY`, `SHUTDOWN`) enforces automated fuel cutoff upon overspeed ($N > 110\%$) or thermal runaway ($EGT > 600^\circ\text{C}$).
* **Memory-Mapped Register Map (CSR):** A 32-bit AXI4-Lite bus interface provides control flags, real-time telemetry readout registers, and dedicated fault-injection triggers.
* **Automated Verification Pipeline:** An end-to-end Python pipeline runs the floating-point reference $\rightarrow$ fixed-point quantization $\rightarrow$ hardware co-simulation (Cocotb/Icarus Verilog) $\rightarrow$ automated Vivado synthesis sweeping.

---

## High-Level System Architecture

The engine core is partitioned into three discrete pipelined processing stages, clocked by `s_axi_aclk` (90.91 MHz) and gated by a 1 ms domain enable pulse (`clk_en_1ms`):

![Top Module Datapath Overview](docs/assets/top_module.svg)

---

## Documentation & Technical Specifications

Detailed engineering specifications, mathematical derivations, and verification matrices are maintained under `docs/`:

| Document | Scope & Contents |
| :--- | :--- |
| [**Mathematical Model**](docs/mathematical_model.md) | Continuous-time ODEs, Brayton-cycle Taylor linearization ($T_{\text{comb-base}}$), forward Euler discretization, and $Q16.16$ scaling proofs. |
| [**Hardware Architecture**](docs/hardware_architecture.md) | RTL datapath submodules, 2-cycle latency balancing, DSP48E1 retiming, overflow saturation clamps, and the 4-state supervisory FSM. |
| [**Register Map (CSR)**](docs/register_map.md) | 32-bit AXI4-Lite memory map (`0x00`–`0x18`), bit-field definitions, byte-strobe policies, and hardware fault-injection triggers. |
| [**Verification & Calibration**](docs/verification_and_calibration.md) | Empirical SR-30 OLS system identification, SQNR quantization analysis, Cocotb co-simulation, and Vivado STA frequency sweeps. |
| [**Safety & Quality Standards**](docs/safety_standards.md) | NASA/JPL "Power of 10" compliance, DO-254 / ISO 26262 alignment, multi-tier static analysis (Ruff, Mypy, Verible, Verilator), and CI/CD gates. |
| [**References & Literature**](docs/references.md) | Academic papers, empirical SR-30 micro-turbojet datasets, and foundational propulsion literature. |

---

## Quickstart & Build Targets

A root-level `Makefile` provides a unified, cross-platform entry point across Windows, Linux, and macOS (auto-detecting `.venv` when present):

| Command | Description | Wrapped Pipeline Stage |
| :--- | :--- | :--- |
| <code>make&nbsp;help</code> | Display the formatted target palette and parameter override syntax | Dynamic inline docstring parser |
| <code>make&nbsp;sim</code> | Run software reference models and Cocotb hardware co-simulation | `python main.py` |
| <code>make&nbsp;calibrate</code> | Run empirical SR-30 OLS system identification and print the report | `python main.py --calibrate` |
| <code>make&nbsp;synth</code> | Run a single Out-of-Context (OOC) Vivado synthesis and STA | `python main.py --synth` |
| <code>make&nbsp;sweep</code> | Execute a binary search clock frequency sweep for $F_{\text{max}}$ | `python main.py --sweep` |
| <code>make&nbsp;lint</code> | Run static code analysis checks (Ruff, Verible, Verilator, Mypy) | `python main.py --lint` |
| <code>make&nbsp;clean</code> | Remove transient artifacts (`sim_build/`, `*.log`, `*.jou`, `results.xml`) | Cross-platform Python cleaner |

### Dynamic Parameter Overrides

Default clock period constraints and frequency sweep intervals can be overridden directly from the command line without modifying source files:

```bash
# Run synthesis with a custom target period constraint (e.g., 8.5 ns)
make synth TARGET_PERIOD=8.5

# Run a binary search frequency sweep across custom bounds [LOW, HIGH] in ns
make sweep SWEEP_LOW_PERIOD=1.5 SWEEP_HIGH_PERIOD=8.0
```

---

## FPGA Implementation & Synthesis Benchmarks

<!-- SYNTH_TABLE_START -->
| Metric / Hardware Resource | Used | Available (xc7a35tcpg236-1) | Utilization [%] |
| :--- | :--- | :--- | :--- |
| **Slice LUTs (Logic)** | 1,552 | 20,800 | 7.46 % |
| **Slice Registers (Flip-Flops)** | 701 | 41,600 | 1.69 % |
| **DSP48E1 Slices** | 4 | 90 | 4.44 % |
| **Target Clock ($F_{	ext{target}}$)** | 90.91 MHz<br>(11.00&nbsp;ns) | - | - |
| **Achieved Clock ($F_{	ext{max}}$)** | **91.26 MHz** | - | - |
| **Worst Negative Slack (WNS)** | **+0.042 ns** | - | **Timing Met** |

*Raw Vivado implementation reports: [`build/synth/utilization.rpt`](build/synth/utilization.rpt) and [`build/synth/timing.rpt`](build/synth/timing.rpt).*
<!-- SYNTH_TABLE_END -->

---

## Repository Structure

```text
.
├── .github/
│   ├── ISSUE_TEMPLATE/
│   │   └── issue_template.md                     # Standardized task & safety issue template
│   ├── workflows/                                # CI/CD pipelines (Cocotb, CodeQL, Links, Mypy, Ruff, Verible, Verilator)
│   ├── CODEOWNERS                                # Automated subsystem reviewer assignment
│   └── pull_request_template.md                  # PR verification & quality gate checklist
├── .vscode/
│   ├── extensions.json                           # Recommended HDL & Python IDE extensions
│   └── settings.json                             # Workspace interpreter & exclusion settings
├── build_synth/                                  # Generated Vivado synthesis and timing reports
├── data/                                         # Empirical SR-30 benchmark & physical realism datasets
├── docs/                                         # Technical specifications, math derivations, and SVG schematics
├── rtl/                                          # Synthesizable Verilog HDL implementation
│   ├── aircraft_engine_simulator_top.v           # Top-level entity with 4-state supervisory FSM
│   ├── axi4_lite.v                               # Memory-mapped bus interface (CSR)
│   ├── calculate_target_values.v                 # Pipelined target state evaluator
│   ├── calculate_derivatives.v                   # Division-free derivative stage
│   ├── calculate_next_steps.v                    # Euler integrator with saturation protection
│   └── clock_prescaler.v                         # Parameterized hardware clock divider
├── scripts/                                      # Automation, calibration & toolchain scripts
│   ├── calculate_metrics.py                      # Unified statistical & SQNR evaluation engine
│   ├── calibrate_gains.py                        # Empirical SR-30 OLS system identification
│   ├── config_loader.py                          # Central Single Source of Truth (CSST) schema validator
│   ├── generate_verilog_header_file.py           # Auto-generates rtl/top_module_params.vh
│   ├── locate_executables.py                     # Multi-tier EDA binary locator
│   ├── quantize.py                               # Fixed-point quantization & saturation utilities
│   ├── run_synthesis.py                          # Python wrapper for automated Vivado timing sweeps
│   └── synth.tcl                                 # Vivado Out-of-Context (OOC) batch script
├── sim_model/                                    # Python reference models & visualization
│   ├── aircraft_engine_simulator_floating.py     # Continuous floating-point reference model
│   ├── aircraft_engine_simulator_fixed_point.py  # Bit-true Q16.16 fixed-point model
│   ├── engine_datapath_fixed_point.py            # Shared bit-true fixed-point arithmetic datapath
│   ├── graph_visualizer.py                       # Matplotlib dual-mode inspection UI
│   └── verify_physical_realism.py                # Steady-state SR-30 operating line verifier
├── tb/                                           # Cocotb hardware-in-the-loop testbench
│   └── test_engine.py                            # AXI bus drivers, telemetry parsers, and assertions
├── .gitattributes                                # Cross-platform line ending normalization
├── .gitignore                                    # Transient build & cache exclusions
├── .pre-commit-config.yaml                       # Automated pipreqs dependency sync hook
├── .ruff.toml                                    # Strict Ruff complexity & statement bounds (NASA/JPL)
├── .rules.verible_lint                           # Verible Verilog lint rule configuration
├── config.toml                                   # Central Single Source of Truth (CSST) parameters
├── LICENSE                                       # Repository license
├── main.py                                       # Top-level execution & simulation runner script
├── Makefile                                      # Cross-platform build & verification entry point
├── pyproject.toml                                # Strict Mypy type-checking configuration
├── README.md                                     # Executive summary & navigation hub
├── requirements.txt                              # Pinned Python dependencies
├── SECURITY.md                                   # Vulnerability disclosure & security policy
└── software_results.csv                          # Golden fixed-point reference trace
```