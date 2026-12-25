# Code Quality, Static Analysis & Verification Practices

[← Back to README](../README.md)

While this project is **not** formally certified to airborne or automotive standards, it follows practical engineering habits borrowed from embedded hardware/software development: deterministic fixed-point arithmetic, bounded function complexity, strict static analysis, and automated regression testing on every change.

Custom Python and Verilog code is expected to pass all configured linters and simulations with **zero warnings** before merging into `main` (with any required Verilator waivers explicitly scoped and tracked in `scripts/lint/.verilator_waivers.vlt`).

---

## 1. Multi-Tier Static Analysis & Linting Stack

The repository runs static checks across both the Python tooling/reference models and the custom synthesizable Verilog RTL:

| Tool | Target Domain | Standards & Flags Enforced | Defect Mode Addressed |
| :--- | :--- | :--- | :--- |
| **Mypy** | Python (`scripts/`, `sim_model/`, `tb/`, `main.py`) | `--strict`, `disallow_untyped_defs = true`, `check_untyped_defs = true`, `warn_return_any = true` (`scripts/lint/pyproject.toml`) | Catches type mismatches, unhandled `None` values, and unsafe numeric conversions before runtime. |
| **Ruff** | Python (`scripts/lint/.ruff.toml`) | `E4`, `E7`, `E9`, `F`, `C90` (McCabe $\le 7$), `PLR0915` ($\le 50$ statements), `PLR0912` ($\le 6$ branches) | Enforces PEP-8 style, removes dead code/unused imports, and keeps functions small and readable. |
| **Verible** | Custom Verilog RTL (`rtl/engine/`, `rtl/soc/`, excluding third-party `picorv32.v`) | `verible-verilog-lint`, `--rules_config scripts/lint/.rules.verible_lint` | Checks formatting, naming conventions, port declarations, and clean synthesizable constructs. |
| **Verilator** | Synthesizable RTL (`aircraft_engine_simulator_top` and `soc_top`) | `-Wall`, `-Wwarn-style`, `-Werror-WIDTH`, `-Werror-UNOPTFLAT`, `-Werror-CASEINCOMPLETE`, `-Werror-LATCH` | Detects bit-width mismatches, inferred latches, incomplete `case` statements, and combinational loop hazards. |

---

## 2. Automated CI/CD Quality Gates

Every push and pull request targeting `main` runs independent automated checks:

* **Hardware Co-Simulation (`ci.yml`):** Executes the floating-point reference, $Q16.16$ fixed-point model, SR-30 benchmark comparison, and the Cocotb + Icarus Verilog test suites (`test_engine` and `test_soc`).
* **Semantic RTL Lint (`verilator.yml`):** Checks custom Verilog top modules under `-Wall` and strict `-Werror-*` rules.
* **Syntax & Style Lint (`verible.yml`):** Verifies Verilog formatting and rule conformance.
* **Type Checking (`mypy.yml`):** Enforces strict static typing across the Python codebase.
* **Complexity & Style (`ruff.yml`):** Enforces style rules, cyclomatic complexity limits, and branch/statement bounds.
* **Hyperlink Audit (`links.yml`):** Validates documentation links via `lychee` to prevent broken references.
* **Security Scanning (`codeql.yml`):** Runs automated static security analysis across Python code and GitHub Actions workflows.