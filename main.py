#* main.py

#* ======= Libraries =======
# ------- Natives. -------
import json
import numpy as np
import os
import shutil
import subprocess
import sys

from argparse import ArgumentParser, Namespace
from pathlib import Path
from subprocess import CompletedProcess
from typing import Any

# ------- Externals. -------
import pandas as pd

#? get_runner(): Factory function, returns a simulator-specific controller.
from cocotb_tools.runner import Runner, get_runner
from numpy import float64
from numpy.typing import NDArray
from pandas import DataFrame

# ------- Customs. -------
from scripts.evaluation.calculate_metrics import CalculatedMetrics, MetricsCalculator
from scripts.evaluation.calibrate import Calibrated, CfgCalibrator, Calibrator
from scripts.evaluation.pareto_sweep import CfgParetoSweeper, ParetoSweeper
from scripts.toolchains.build_firmware import CfgFirmwareBuilder, FirmwareBuilder
from scripts.toolchains.locate_executables import CfgExecutableLocater, ExecutableLocater
from scripts.toolchains.run_synthesis import CfgSynthesisRunner, SynthesisRunner
from scripts.utils.cfg_loader import CfgLoader, SystemCfg
from scripts.utils.generate_header_file import generate_header_file
from scripts.utils.quantize import quantize_float
from sim_model.aircraft_engine_simulator_fixed_point import (
    AircraftEngineSimulatorFixedPoint,
    CfgAircraftEngineSimulatorFixedPoint,
)
from sim_model.aircraft_engine_simulator_floating import (
    AircraftEngineSimulatorFloating,
    CfgAircraftEngineSimulatorFloating,
)
from sim_model.aircraft_engine_simulator_results import AircraftEngineSimulatorResults
from sim_model.engine_datapath_fixed_point import CfgEngineDatapathFixedPoint, EngineDatapathFixedPoint
from scripts.evaluation.graph_visualizer import CfgGraphVisualizer, GraphVisualizer
from sim_model.verify_physical_realism import CfgPhysicalRealismVerifier, PhysicalRealismVerifier

#* ======= Main Pipeline =======
if __name__ == "__main__":
    #* -------------------------------------------------------------------------
    #* [STAGE 1] System Paths & Root Configuration (CSST)
    #* -------------------------------------------------------------------------
    MAIN_DIR_PATH: Path = Path(__file__).resolve().parent
    CONFIG_FILE_PATH: Path = MAIN_DIR_PATH / "config.toml"
    README_FILE_PATH: Path = MAIN_DIR_PATH / "README.md"

    BUILD_DIR_PATH: Path = MAIN_DIR_PATH / "build"
    BUILD_FIRMWARE_DIR_PATH: Path = BUILD_DIR_PATH / "firmware"
    MEM_INIT_HEX_FILE_PATH: Path = BUILD_FIRMWARE_DIR_PATH / "boot_ram.mem"
    SIM_DIR_PATH: Path = BUILD_DIR_PATH / "sim"
    SIM_ENGINE_DIR_PATH: Path = SIM_DIR_PATH / "engine"
    SIM_SOC_DIR_PATH: Path = SIM_DIR_PATH / "soc"
    SYNTH_DIR_PATH: Path = BUILD_DIR_PATH / "synth"

    DATA_DIR_PATH: Path = MAIN_DIR_PATH / "data"
    INPUT_DIR_PATH: Path = DATA_DIR_PATH / "input"
    SR30_BENCHMARK_FILE_PATH: Path = INPUT_DIR_PATH / "sr30_benchmark.csv"
    OUTPUT_DIR_PATH: Path = DATA_DIR_PATH / "output"
    CSV_DIR_PATH: Path = OUTPUT_DIR_PATH / "csv"
    COOLING_RATIO_CALIBRATION_RESULTS_FILE_PATH: Path = CSV_DIR_PATH / "cooling_ratio_calibration_results.csv"
    PARETO_SWEEP_RESULTS_FILE_PATH: Path = CSV_DIR_PATH / "pareto_sweep_results.csv"
    PHYSICAL_REALISM_TEST_RESULTS_FILE_PATH: Path = CSV_DIR_PATH / "physical_realism_test_results.csv"
    SOC_SMOKE_TEST_RESULTS_FILE_PATH: Path = CSV_DIR_PATH / "soc_smoke_test_results.csv"
    SOFTWARE_RESULTS_FILE_PATH: Path = CSV_DIR_PATH / "software_results.csv"
    GRAPH_DIR_PATH: Path = OUTPUT_DIR_PATH / "graph"

    FIRMWARE_DIR_PATH: Path = MAIN_DIR_PATH / "firmware"
    ASM_DIR_PATH: Path = FIRMWARE_DIR_PATH / "asm"
    C_DIR_PATH: Path = FIRMWARE_DIR_PATH / "c"
    LINKER_FILE_PATH: Path = FIRMWARE_DIR_PATH / "linker.ld"

    RTL_DIR_PATH: Path = MAIN_DIR_PATH / "rtl"
    ENGINE_DIR_PATH: Path = RTL_DIR_PATH / "engine"
    PICORV32_DIR_PATH: Path = RTL_DIR_PATH / "picorv32"
    PICORV32_FILE_PATH: Path = PICORV32_DIR_PATH / "picorv32.v"
    SOC_DIR_PATH: Path = RTL_DIR_PATH / "soc"

    SCRIPTS_DIR_PATH: Path = MAIN_DIR_PATH / "scripts"
    LINT_DIR_PATH: Path = SCRIPTS_DIR_PATH / "lint"
    VERILATOR_WAIVERS_FILE_PATH: Path = LINT_DIR_PATH / ".verilator_waivers.vlt"
    TCL_DIR_PATH: Path = SCRIPTS_DIR_PATH / "tcl"
    TCL_SCRIPT_PATH: Path = TCL_DIR_PATH / "synth.tcl"

    TB_DIR_PATH: Path = MAIN_DIR_PATH / "tb"
    CFG_JSON_PATH: Path = TB_DIR_PATH / "cfg.json"

    # -> Hardware Source Definitions.
    ENGINE_TOP_MODULE_FILE_NAME: str = "aircraft_engine_simulator_top"
    ENGINE_TOP_MODULE_FILE_PATH: Path = ENGINE_DIR_PATH / f"{ENGINE_TOP_MODULE_FILE_NAME}.v"
    ENGINE_SRC_FILE_PATHS: list[Path] = [
        ENGINE_DIR_PATH / "clock_prescaler.v",
        ENGINE_DIR_PATH / "calculate_target_values.v",
        ENGINE_DIR_PATH / "calculate_derivatives.v",
        ENGINE_DIR_PATH / "calculate_next_steps.v",
        ENGINE_DIR_PATH / "axi4_lite.v",
        ENGINE_TOP_MODULE_FILE_PATH,
    ]

    SOC_TOP_MODULE_FILE_NAME: str = "soc_top"
    SOC_TOP_MODULE_FILE_PATH: Path = SOC_DIR_PATH / f"{SOC_TOP_MODULE_FILE_NAME}.v"
    SOC_SRC_FILE_PATHS: list[Path] = [
        *ENGINE_SRC_FILE_PATHS,
        PICORV32_FILE_PATH,
        SOC_DIR_PATH / "axi4_lite_interconnect.v",
        SOC_DIR_PATH / "mem.v",
        SOC_TOP_MODULE_FILE_PATH
    ]

    # -> Central Single Source of Truth (CSST).
    cfg_loader = CfgLoader()
    cfg: SystemCfg = cfg_loader.load_cfg(cfg_file_path = CONFIG_FILE_PATH)

    # -> Derived Physics Parameters.
    slowest_time_const: float = max(
        cfg.inertia.rotor_inertial_time_const,
        cfg.inertia.pressure_volume_time_const,
        cfg.inertia.thermal_time_const,
    )
    # Dynamic plateau hold duration ensuring transient decay (> 4*tau).
    settling_duration: float = slowest_time_const * (-np.log(cfg.inertia.settling_band))
    plateau_duration: float = float(np.ceil(settling_duration))

    # -> Other Constants.
    STATE_NAMES: list[str] = [
        "Fuel Flow",
        "Rotational Speed",
        "Compressor Pressure",
        "Exhaust Gas Temperature"
    ]

    #* -------------------------------------------------------------------------
    #* [STAGE 2] Command-Line Interface & Argument Parsing
    #* -------------------------------------------------------------------------
    parser = ArgumentParser(description="Aircraft Engine Simulation & Verification Pipeline.")

    # Mutually exclusive synthesis triggers: either a single target run OR a frequency sweep.
    synthesizer_group = parser.add_mutually_exclusive_group()

    synthesizer_group.add_argument(
        "--synth",
        nargs = "?",
        const = cfg.synthesis.synth_target_period,
        type = float,
        default = None,
        help = f"Run single Out-of-Context synthesis. Optional target period in [ns] (default: {cfg.synthesis.synth_target_period}).",
    )

    synthesizer_group.add_argument(
        "--sweep",
        nargs = "*",
        type = float,
        default = None,
        metavar = ("LOW", "HIGH"),
        help = "Execute binary search frequency sweep. Pass 0 arguments for defaults or 2 bounds: LOW HIGH in [ns].",
    )

    parser.add_argument(
        "--lint",
        action = "store_true",
        help = "Run Ruff, Verible, Verilator, and Mypy static quality checks.",
    )

    parser.add_argument(
        "--calibrate",
        action = "store_true",
        help = "Run empirical SR-30 system identification and display calibrated gains."
    )

    parser.add_argument(
        "--test",
        type = str,
        default = None,
        help = "Specify a single Cocotb test case to run (defaults to running all tests)."
    )

    parser.add_argument(
        "--pareto",
        action = "store_true",
        help = "Run fixed-point Q-format pareto sweep and export analysis to csv."
    )

    args: Namespace = parser.parse_args()

    #* -------------------------------------------------------------------------
    #* [STAGE 3] Toolchain Locating & Environment Provisioning
    #* -------------------------------------------------------------------------
    cfg_executable_locater = CfgExecutableLocater(
        hardcoded_iverilog_path = Path("C:/iverilog/bin"),
        hardcoded_verilator_path = Path("D:/Programs/oss-cad-suite"),
        hardcoded_vivado_path = Path("D:/Programs/2025.2/Vivado/bin/vivado.bat"),
        hardcoded_riscv_toolchain_path = Path("/opt/riscv/xpack-riscv-none-elf-gcc-15.2.0-1")
    )
    executable_locater = ExecutableLocater(cfg_executable_locater = cfg_executable_locater)

    # Locates Icarus Verilog and adds to system PATH if found locally.
    iverilog_executable_path: Path | None = None
    try:
        iverilog_executable_path = executable_locater.locate_iverilog_executable()
        iverilog_bin_dir: str = str(iverilog_executable_path.parent)

        if iverilog_bin_dir not in os.environ.get("PATH", ""):
            os.environ["PATH"] = iverilog_bin_dir + os.pathsep + os.environ.get("PATH", "")
    except FileNotFoundError:
        print("[NOTE] Icarus Verilog not found locally (hardware sim will be enforced in CI).")

    # Silences Python warning filter for Cocotb runner.
    os.environ["PYTHONWARNINGS"] = "ignore::DeprecationWarning"

    #* -------------------------------------------------------------------------
    #* [STAGE 4] Hardware Code Generation & Inter-Module Export
    #* -------------------------------------------------------------------------
    # Exports testbench configurations.
    tb_config: dict[str, dict[str, Any]] = {
        "test_engine": {
            "addr_control": cfg.register.addr_control,
            "addr_status": cfg.register.addr_status,
            "addr_fuel_flow_cmd": cfg.register.addr_fuel_flow_cmd,
            "addr_speed": cfg.register.addr_speed,
            "addr_pressure": cfg.register.addr_pressure,
            "addr_temperature": cfg.register.addr_temperature,
            "addr_fault_injection": cfg.register.addr_fault_injection,
            "software_results_file_path_str": str(SOFTWARE_RESULTS_FILE_PATH),
            "simulation_step": cfg.simulation.simulation_step,
            "total_simulation_time": cfg.simulation.total_simulation_time,
            "fractional_bit_width": cfg.representation.fractional_bit_width,
            "max_exhaust_gas_temperature": cfg.limit.max_exhaust_gas_temperature,
            "smoke_test_duration": cfg.tb_engine.smoke_test_duration,
            "compressor_stall_test_duration": cfg.tb_engine.compressor_stall_test_duration,
            "max_thermal_threshold_cross_duration": cfg.tb_engine.max_thermal_threshold_cross_duration,
            "axi_decoupled_delay_cycles": cfg.tb_engine.axi_decoupled_delay_cycles
        },
        "test_soc": {
            "simulation_step": cfg.simulation.simulation_step,
            "settling_duration": cfg.tb_soc.settling_duration,
            "smoke_test_fuel_flow": cfg.tb_soc.smoke_test_fuel_flow,
            "target_speed": cfg.controller.target_speed_quantized,
            "target_fuel_flow": quantize_float(
                val = (cfg.controller.target_speed / cfg.gain.speed_gain_coeff),
                int_bit_width = cfg.representation.int_bit_width,
                fractional_bit_width = cfg.representation.fractional_bit_width,
                signed = True
            ),
            "max_fuel_flow": cfg.controller.max_fuel_flow,
            "soc_smoke_test_results_file_path_str": str(SOC_SMOKE_TEST_RESULTS_FILE_PATH)
        }
    }

    try:
        CFG_JSON_PATH.parent.mkdir(
            parents = True,
            exist_ok = True
        )
        with open(
            file = CFG_JSON_PATH,
            mode = "w",
            encoding = "utf-8"
        ) as f:
            json.dump(
                tb_config,
                f,
                indent = 4
            )
    except TypeError as err:
        raise TypeError(
            f"Failed to serialize testbench configurations into JSON format: {err}"
        ) from err
    except OSError as err:
        raise RuntimeError(
            f"Failed to write testbench configuration to '{CFG_JSON_PATH}': {err}"
        ) from err

    # Synthesizable Parameter Dictionaries.
    ENGINE_MATH_PARAMS: dict[str, int] = {
        "INT_BIT_WIDTH": cfg.representation.int_bit_width,
        "FRACTIONAL_BIT_WIDTH": cfg.representation.fractional_bit_width,
        "AMBIENT_PRESSURE": cfg.ambient.ambient_pressure_quantized,
        "AMBIENT_TEMPERATURE": cfg.ambient.ambient_temperature_quantized,
        "SPEED_GAIN_COEFF": cfg.gain.speed_gain_coeff_quantized,
        "COMPRESSOR_PRESSURE_GAIN": cfg.gain.compressor_pressure_gain_quantized,
        "COMBUSTION_HEAT_GAIN": cfg.gain.combustion_heat_gain_quantized,
        "MASS_OVERFLOW_COOLING_GAIN": cfg.gain.mass_overflow_cooling_gain_quantized,
        "COMBUSTION_BASE_TEMPERATURE": cfg.gain.combustion_base_temperature_quantized,
        "PRE_CALCULATED_ROTOR_INERTIAL_TIME_CONST": cfg.inertia.pre_calculated_rotor_inertial_time_const_quantized,
        "PRE_CALCULATED_PRESSURE_VOLUME_TIME_CONST": cfg.inertia.pre_calculated_pressure_volume_time_const_quantized,
        "PRE_CALCULATED_THERMAL_TIME_CONST": cfg.inertia.pre_calculated_thermal_time_const_quantized,
        "MAX_ROTATIONAL_SPEED": cfg.limit.max_rotational_speed_quantized,
        "MAX_EXHAUST_GAS_TEMPERATURE": cfg.limit.max_exhaust_gas_temperature_quantized,
    }

    ENGINE_TOP_MODULE_PARAMS: dict[str, int] = {
        **ENGINE_MATH_PARAMS,
        "SYSTEM_CLK_FREQ": 100_000_000,
        "TARGET_CLK_FREQ": 1_000,
    }

    SOC_TOP_MODULE_PARAMS: dict[str, int | str] = {
        **ENGINE_TOP_MODULE_PARAMS,
        "MEM_SIZE_BYTES": cfg.memory.mem_size_bytes,
        "MEM_INIT_HEX_FILE": str(MEM_INIT_HEX_FILE_PATH)
    }

    ENGINE_COCOTB_PARAMS: dict[str, int] = {
        **ENGINE_MATH_PARAMS,
        "SYSTEM_CLK_FREQ": 25,
        "TARGET_CLK_FREQ": 1,
    }

    SOC_COCOTB_PARAMS: dict[str, int] = {
        **ENGINE_COCOTB_PARAMS,
        "MEM_SIZE_BYTES": cfg.memory.mem_size_bytes
    }

    cycles_per_engine_tick = int(ENGINE_COCOTB_PARAMS["SYSTEM_CLK_FREQ"] / ENGINE_COCOTB_PARAMS["TARGET_CLK_FREQ"])
    tick_per_control_step = int(cfg.controller.control_step / cfg.simulation.simulation_step)
    FIRMWARE_PARAMS: dict[str, int] = {
        "FRACTIONAL_BIT_WIDTH": cfg.representation.fractional_bit_width,
        "PROPORTIONAL_GAIN": cfg.controller.proportional_gain_quantized,
        "INTEGRAL_GAIN": cfg.controller.integral_gain_quantized,
        "MIN_FUEL_FLOW": cfg.controller.min_fuel_flow_quantized,
        "MAX_FUEL_FLOW": cfg.controller.max_fuel_flow_quantized,
        "TARGET_SPEED": cfg.controller.target_speed_quantized,
        "WAIT_DURATION_CYCLES": (cycles_per_engine_tick * tick_per_control_step)
    }

    # Generates Verilog & C Parameter Include Headers.
    generate_header_file(
        file_name = "engine_top_module_params.vh",
        language = "verilog",
        params = ENGINE_TOP_MODULE_PARAMS,
        header_file_dir_path = ENGINE_DIR_PATH,
    )
    generate_header_file(
        file_name = "soc_top_module_params.vh",
        language = "verilog",
        params = SOC_TOP_MODULE_PARAMS,
        header_file_dir_path = SOC_DIR_PATH
    )

    generate_header_file(
        file_name = "firmware_params.h",
        language = "c",
        params = FIRMWARE_PARAMS,
        header_file_dir_path = C_DIR_PATH
    )


    #* -------------------------------------------------------------------------
    #* [STAGE 5] Static Analysis & Code Quality Gates (Optional Flag)
    #* -------------------------------------------------------------------------
    if args.lint:
        print()
        print("Running linters (Ruff, Verible, Verilator, and Mypy)...")

        # -> Ruff Python Lint.
        ruff_status: str
        ruff_path: str | None = shutil.which(cmd="ruff")
        if ruff_path is not None:
            ruff_cmd: list[str] = [
                "ruff",
                "check",
                "--config",
                "scripts/lint/.ruff.toml",
                "."
            ]
            ruff_result: CompletedProcess[str] = subprocess.run(
                args = ruff_cmd,
                cwd = MAIN_DIR_PATH,
                text = True
            )
            ruff_status = "SUCCESS" if ruff_result.returncode == 0 else "FAILED"
            print(f"-> [{ruff_status}] Ruff")
        else:
            ruff_status = "NOT FOUND"
            print(f"[{ruff_status}] Ruff not found locally (enforced via GitHub Action 'Ruff').")

        # -> Verible Verilog Syntax Lint.
        verible_status: str
        verible_path: str | None = shutil.which(cmd = "verible-verilog-lint")
        if verible_path is not None:
            verilog_file_paths: list[str] = [
                str(file_path)
                for file_path in sorted(RTL_DIR_PATH.rglob("*"))
                if file_path.is_file()
                and file_path.suffix in {".v", ".sv"}
                and file_path.name != "picorv32.v"
            ]
            if verilog_file_paths:
                verible_cmd: list[str] = [
                    "verible-verilog-lint",
                    "--rules_config",
                    "scripts/lint/.rules.verible_lint"
                ] + verilog_file_paths
                verible_result: CompletedProcess[str] = subprocess.run(
                    args = verible_cmd,
                    cwd = MAIN_DIR_PATH,
                    text = True
                )
                verible_status = "SUCCESS" if verible_result.returncode == 0 else "FAILED"
                print(f"-> [{verible_status}] Verible")
            else:
                verible_status = "SUCCESS"
                print(f"-> [{verible_status}] Verible (no custom RTL files found).")
        else:
            verible_status = "NOT FOUND"
            print(f"[{verible_status}] Verible not found locally (enforced via GitHub Action 'Verible').")

        # -> Verilator Semantic Lint.
        verilator_status: str
        verilator_executable_path: Path | None = None
        try:
            verilator_executable_path = executable_locater.locate_verilator_executable()
            verilator_bin_dir: str = str(verilator_executable_path.parent)

            if verilator_bin_dir not in os.environ.get("PATH", ""):
                os.environ["PATH"] = verilator_bin_dir + os.pathsep + os.environ.get("PATH", "")
        except FileNotFoundError:
            print()
            print("[NOTE] Verilator not found locally (Linting will be enforced in CI).")

        if verilator_executable_path is not None:
            rtl_include_flags: list[str] = [
                f"-I{include_flag}"
                for include_flag in [
                    RTL_DIR_PATH,
                    *sorted(dir for dir in RTL_DIR_PATH.rglob("*")
                    if dir.is_dir())
                ]
            ]

            verilator_waiver_args: list[str] = [str(VERILATOR_WAIVERS_FILE_PATH)] if VERILATOR_WAIVERS_FILE_PATH.is_file() else []

            # Lints each top module.
            verilator_targets: list[tuple[str, Path]] = [
                ("aircraft_engine_simulator_top", ENGINE_TOP_MODULE_FILE_PATH),
                ("soc_top", SOC_TOP_MODULE_FILE_PATH)
            ]

            verilator_passed: bool = True
            for top_module_name, top_module_file_path in verilator_targets:
                verilator_cmd: list[str] = [
                    str(verilator_executable_path),
                    "--lint-only",
                    "-Wall",
                    "-Wwarn-style",
                    "-Werror-WIDTH",
                    "-Werror-UNOPTFLAT",
                    "-Werror-CASEINCOMPLETE",
                    "-Werror-LATCH",
                    "--top-module",
                    top_module_name,
                    *rtl_include_flags,
                    *verilator_waiver_args,
                    "-v",
                    str(PICORV32_FILE_PATH),
                    str(top_module_file_path)
                ]
                verilator_result: CompletedProcess[str] = subprocess.run(
                    args = verilator_cmd,
                    cwd = MAIN_DIR_PATH,
                    text = True
                )
                if verilator_result.returncode != 0:
                    verilator_passed = False

            verilator_status = "SUCCESS" if verilator_passed else "FAILED"
            print(f"-> [{verilator_status}] Verilator")

        else:
            verilator_status = "NOT FOUND"
            print(f"[{verilator_status}] Verilator not found locally (enforced via GitHub Action 'Verilator').")

        # -> Mypy Strict Static Type Check.
        mypy_status: str
        mypy_path: str | None = shutil.which(cmd="mypy")
        if mypy_path is not None:
            mypy_cmd: list[str] = [
                "mypy",
                "--config-file",
                "scripts/lint/pyproject.toml",
                "--no-incremental",
                "."
            ]
            mypy_result: CompletedProcess[str] = subprocess.run(
                args = mypy_cmd,
                cwd = MAIN_DIR_PATH,
                text = True
            )
            mypy_status = "SUCCESS" if mypy_result.returncode == 0 else "FAILED"
            print(f"-> [{mypy_status}] Mypy")
        else:
            mypy_status = "NOT FOUND"
            print(f"[{mypy_status}] Mypy not found locally (enforced via GitHub Action 'Mypy').")

        # Enforces zero-warning policy across linters.
        if (ruff_status != "FAILED") and \
           (verible_status != "FAILED") and \
           (verilator_status != "FAILED") and \
           (mypy_status != "FAILED"):
            print("--> Linting passed! <--")
            sys.exit(0)
        else:
            print("--> Linting failed! <--")
            sys.exit(1)

    #* -------------------------------------------------------------------------
    #* [STAGE 6] Subsystem Instantiations
    #* -------------------------------------------------------------------------
    # -> Floating-Point Continuous Model.
    cfg_aircraft_engine_simulator_floating = CfgAircraftEngineSimulatorFloating(
        simulation_step = cfg.simulation.simulation_step,
        total_simulation_time = cfg.simulation.total_simulation_time,
        ambient_pressure = cfg.ambient.ambient_pressure,
        ambient_temperature = cfg.ambient.ambient_temperature,
        rotor_inertial_time_const = cfg.inertia.rotor_inertial_time_const,
        pressure_volume_time_const = cfg.inertia.pressure_volume_time_const,
        thermal_time_const = cfg.inertia.thermal_time_const,
        speed_gain_coeff = cfg.gain.speed_gain_coeff,
        compressor_pressure_gain = cfg.gain.compressor_pressure_gain,
        combustion_heat_gain = cfg.gain.combustion_heat_gain,
        mass_overflow_cooling_gain = cfg.gain.mass_overflow_cooling_gain,
        combustion_base_temperature = cfg.gain.combustion_base_temperature,
        max_rotational_speed = cfg.limit.max_rotational_speed,
        max_exhaust_gas_temperature = cfg.limit.max_exhaust_gas_temperature,
    )
    aircraft_engine_simulator_floating = AircraftEngineSimulatorFloating(
        cfg_aircraft_engine_simulator_floating = cfg_aircraft_engine_simulator_floating
    )

    # -> Engine Datapath Fixed Point.
    cfg_engine_datapath_fixed_point = CfgEngineDatapathFixedPoint(
        fractional_bit_width = cfg.representation.fractional_bit_width,
        ambient_pressure_quantized = cfg.ambient.ambient_pressure_quantized,
        ambient_temperature_quantized = cfg.ambient.ambient_temperature_quantized,
        pre_calculated_rotor_inertial_time_const_quantized = cfg.inertia.pre_calculated_rotor_inertial_time_const_quantized,
        pre_calculated_pressure_volume_time_const_quantized = cfg.inertia.pre_calculated_pressure_volume_time_const_quantized,
        pre_calculated_thermal_time_const_quantized = cfg.inertia.pre_calculated_thermal_time_const_quantized,
        combustion_base_temperature_quantized = cfg.gain.combustion_base_temperature_quantized
    )
    engine_datapath_fixed_point = EngineDatapathFixedPoint(
        cfg_engine_datapath_fixed_point = cfg_engine_datapath_fixed_point
    )

    # -> Bit-True Q16.16 Fixed-Point Model.
    cfg_aircraft_engine_simulator_fixed_point = CfgAircraftEngineSimulatorFixedPoint(
        simulation_step = cfg.simulation.simulation_step,
        total_simulation_time = cfg.simulation.total_simulation_time,
        ambient_pressure_quantized = cfg.ambient.ambient_pressure_quantized,
        ambient_temperature_quantized = cfg.ambient.ambient_temperature_quantized,
        speed_gain_coeff_quantized = cfg.gain.speed_gain_coeff_quantized,
        compressor_pressure_gain_quantized = cfg.gain.compressor_pressure_gain_quantized,
        combustion_heat_gain_quantized = cfg.gain.combustion_heat_gain_quantized,
        mass_overflow_cooling_gain_quantized = cfg.gain.mass_overflow_cooling_gain_quantized,
        combustion_base_temperature_quantized = cfg.gain.combustion_base_temperature_quantized,
        max_rotational_speed_quantized = cfg.limit.max_rotational_speed_quantized,
        max_exhaust_gas_temperature_quantized = cfg.limit.max_exhaust_gas_temperature_quantized,
        software_results_file_path = SOFTWARE_RESULTS_FILE_PATH
    )
    aircraft_engine_simulator_fixed_point = AircraftEngineSimulatorFixedPoint(
        cfg_aircraft_engine_simulator_fixed_point = cfg_aircraft_engine_simulator_fixed_point,
        engine_datapath_fixed_point = engine_datapath_fixed_point
    )

    # -> Telemetry Graph Visualizer (IEEE Publication Palette).
    cfg_graph_visualizer = CfgGraphVisualizer(
        # Fuel Flow: Slate Grey (Floating = light, Fixed-Point = deep slate).
        fuel_flow_floating_linestyle = "-",
        fuel_flow_floating_color = "#94A3B8",
        fuel_flow_floating_linewidth = 1.6,
        fuel_flow_fixed_point_linestyle = "--",
        fuel_flow_fixed_point_color = "#1E293B",
        fuel_flow_fixed_point_linewidth = 1.8,

        # Rotational Speed: Aerospace Blue (Floating = cobalt, Fixed-Point = deep navy).
        speed_floating_linestyle = "-",
        speed_floating_color = "#38BDF8",
        speed_floating_linewidth = 1.6,
        speed_fixed_point_linestyle = "--",
        speed_fixed_point_color = "#0369A1",
        speed_fixed_point_linewidth = 2.0,

        # Fuel Flow & Speed Grid.
        fuel_flow_and_speed_grid_linestyle = "--",
        fuel_flow_and_speed_grid_alpha = 0.5,

        # Compressor Pressure: Amethyst / Royal Indigo.
        pressure_floating_linestyle = "-",
        pressure_floating_color = "#A855F7",
        pressure_floating_linewidth = 1.6,
        pressure_fixed_point_linestyle = "--",
        pressure_fixed_point_color = "#6B21A8",
        pressure_fixed_point_linewidth = 2.0,

        # Pressure Grid.
        pressure_grid_linestyle = "--",
        pressure_grid_alpha = 0.5,

        # Exhaust Gas Temperature: Thermal Amber & Crimson.
        temperature_floating_linestyle = "-",
        temperature_floating_color = "#FB923C",
        temperature_floating_linewidth = 1.6,
        temperature_fixed_point_linestyle = "--",
        temperature_fixed_point_color = "#C2410C",
        temperature_fixed_point_linewidth = 2.0,

        # Temperature Grid.
        temperature_grid_linestyle = "--",
        temperature_grid_alpha = 0.5,

        # Failure & Safety Trip Thresholds.
        max_speed = cfg.limit.max_rotational_speed,
        engine_failure_line_color = "#DC2626",
        engine_failure_line_linestyle = "--",
        engine_failure_line_linewidth = 1.6,
        engine_failure_text_color = "#991B1B",
        engine_failure_text_fontsize = 9,
        engine_failure_text_fontweight = "bold",

        # Output directory.
        graph_dir_path = GRAPH_DIR_PATH
    )
    graph_visualizer = GraphVisualizer(cfg_graph_visualizer = cfg_graph_visualizer)

    # -> Vivado Synthesis Automation Runner.
    cfg_synthesis_runner = CfgSynthesisRunner(
        main_dir_path = MAIN_DIR_PATH,
        synth_dir_path = SYNTH_DIR_PATH,
        scripts_dir_path = SCRIPTS_DIR_PATH,
        tcl_script_path = TCL_SCRIPT_PATH,
        readme_file_path = README_FILE_PATH,
    )
    synthesis_runner = SynthesisRunner(cfg_synthesis_runner = cfg_synthesis_runner)

    # -> Physical Realism Verifier (Empirical SR-30 Benchmark).
    cfg_physical_realism_verifier = CfgPhysicalRealismVerifier(
        sr30_benchmark_file_path = SR30_BENCHMARK_FILE_PATH,
        simulation_step = cfg.simulation.simulation_step,
        plateau_duration=plateau_duration,
        speed_gain_coeff_quantized = cfg.gain.speed_gain_coeff_quantized,
        compressor_pressure_gain_quantized = cfg.gain.compressor_pressure_gain_quantized,
        combustion_heat_gain_quantized = cfg.gain.combustion_heat_gain_quantized,
        mass_overflow_cooling_gain_quantized = cfg.gain.mass_overflow_cooling_gain_quantized,
        combustion_base_temperature_quantized = cfg.gain.combustion_base_temperature_quantized,
        physical_realism_test_results_file_path = PHYSICAL_REALISM_TEST_RESULTS_FILE_PATH,
    )
    physical_realism_verifier = PhysicalRealismVerifier(
        cfg_physical_realism_verifier = cfg_physical_realism_verifier,
        engine_datapath_fixed_point = engine_datapath_fixed_point,
    )

    # -> Gains Calibrator.
    cfg_gains_calibrator = CfgCalibrator(
        sr30_benchmark_file_path = SR30_BENCHMARK_FILE_PATH,
        cooling_ratio_calibration_results_file_path = COOLING_RATIO_CALIBRATION_RESULTS_FILE_PATH,
        fractional_bit_width = cfg.representation.fractional_bit_width,
        int_bit_width = cfg.representation.int_bit_width
    )
    gains_calibrator = Calibrator(cfg_calibrator = cfg_gains_calibrator)

    # -> Firmware Builder.
    cfg_firmware_builder = CfgFirmwareBuilder(
        firmware_src_file_paths = [
            ASM_DIR_PATH / "crt0.s",
            C_DIR_PATH / "main.c",
            C_DIR_PATH / "controller.c"
        ],
        build_firmware_dir_path = BUILD_FIRMWARE_DIR_PATH,
        include_dir_paths = [C_DIR_PATH],
        linker_file_path = LINKER_FILE_PATH,
        firmware_output_file_name = "firmware_output",
        mem_init_hex_file_name = cfg.memory.mem_init_hex_file_name,
        mem_size_bytes = cfg.memory.mem_size_bytes
    )
    firmware_builder = FirmwareBuilder(
        cfg_firmware_builder = cfg_firmware_builder,
        executable_locater = executable_locater
    )

    # -> Pareto Sweeper.
    cfg_pareto_sweeper = CfgParetoSweeper(
        min_int_bit_width = 0, #TODO If possible, calculate dynamically?
        max_int_bit_width = 32,
        pareto_sweep_results_file_path = PARETO_SWEEP_RESULTS_FILE_PATH
    )
    pareto_sweeper = ParetoSweeper(
        cfg_pareto_sweeper = cfg_pareto_sweeper,
        aircraft_engine_simulator_fixed_point = aircraft_engine_simulator_fixed_point
    )

    #* -------------------------------------------------------------------------
    #* [STAGE 7] System Identification & Calibration
    #* -------------------------------------------------------------------------
    if args.calibrate:
        print()
        print("Running Empirical SR-30 System Identification (PLS Calibration)...")

        calibrated_gains: Calibrated = gains_calibrator.run_calibration(
            ambient_conditions = (
                cfg.ambient.ambient_pressure,
                cfg.ambient.ambient_temperature
            )
        )

        # Prints the formatted summary report here.
        Calibrator.print_calibration_report(calibrated_gains = calibrated_gains)

        # Plots the graph.
        graph_visualizer.run_cooling_ratio_visualization(
            cooling_ratio_calibration_results_file_path = COOLING_RATIO_CALIBRATION_RESULTS_FILE_PATH,
            show_plots = False
        )

        sys.exit(0) # Calibration is an offline inspection task.

    #* -------------------------------------------------------------------------
    #* [STAGE 8] Continuous 64-Bit Floating-Point Reference Execution
    #* -------------------------------------------------------------------------
    # Runs the continuous nonlinear ODE model using standard 64-bit floats to
    #   establish the golden baseline trajectory.
    aircraft_engine_simulator_results_floating: AircraftEngineSimulatorResults = aircraft_engine_simulator_floating.run_simulation(
        initial_conditions = (
            0.0,
            cfg.ambient.ambient_pressure,
            cfg.ambient.ambient_temperature
        )
    )

    fuel_flow_history_floating: NDArray[float64] = aircraft_engine_simulator_results_floating.fuel_flow.astype(float64)
    speed_history_floating: NDArray[float64] = aircraft_engine_simulator_results_floating.speed.astype(float64)
    pressure_history_floating: NDArray[float64] = aircraft_engine_simulator_results_floating.pressure.astype(float64)
    temperature_history_floating: NDArray[float64] = aircraft_engine_simulator_results_floating.temperature.astype(float64)

    histories_floating: list[NDArray[float64]] = [
        fuel_flow_history_floating,
        speed_history_floating,
        pressure_history_floating,
        temperature_history_floating
    ]

    #* -------------------------------------------------------------------------
    #* [STAGE 9] Fixed-Point Design-Space Exploration (Pareto Q-Format Sweep)
    #* -------------------------------------------------------------------------
    # Takes the floating reference and executes the pareto sweep across candidate-
    #   bit-widths and exporting the results into csv file.
    if args.pareto:
        print()
        print("Running Fixed-Point Pareto Sweep ...")

        pareto_sweep_results_matrix: NDArray[float64] = pareto_sweeper.run_pareto_sweep(
            state_names = STATE_NAMES,
            histories_floating = histories_floating
        )

        graph_visualizer.run_pareto_visualization(
            pareto_results_csv_file_path = PARETO_SWEEP_RESULTS_FILE_PATH,
            show_plots = False,
        )

        sys.exit(0)

    #* -------------------------------------------------------------------------
    #* [STAGE 10] Nominal Fixed-Point Simulation & Quantization Analysis
    #* -------------------------------------------------------------------------
    # Runs the nominal fixed-point model (e.g. Q16.16), computes SQNR / RMSE residuals
    #   against the float reference and triggers.
    aircraft_engine_simulator_results_fixed_point: AircraftEngineSimulatorResults = aircraft_engine_simulator_fixed_point.run_simulation(
        initial_conditions = (
            0,
            cfg.ambient.ambient_pressure_quantized,
            cfg.ambient.ambient_temperature_quantized,
        ),
        int_bit_width = cfg.representation.int_bit_width,
        fractional_bit_width = cfg.representation.fractional_bit_width
    )

    # Scales fixed-point integer LSBs back to physical engineering units for comparison.
    FIXED_POINT_SCALE_FACTOR: int = 2 ** cfg.representation.fractional_bit_width

    fuel_flow_history_fixed_point_scaled: NDArray[float64] = aircraft_engine_simulator_results_fixed_point.fuel_flow / FIXED_POINT_SCALE_FACTOR
    speed_history_fixed_point_scaled: NDArray[float64] = aircraft_engine_simulator_results_fixed_point.speed / FIXED_POINT_SCALE_FACTOR
    pressure_history_fixed_point_scaled: NDArray[float64] = aircraft_engine_simulator_results_fixed_point.pressure / FIXED_POINT_SCALE_FACTOR
    temperature_history_fixed_point_scaled: NDArray[float64] = aircraft_engine_simulator_results_fixed_point.temperature / FIXED_POINT_SCALE_FACTOR

    # Computes numerical quantization error residuals.
    print()
    print("Quantization Verification Results: ")

    state_floating_fixed: tuple[
        list[str], # State Names.
        list[NDArray[float64]], # Reference Signals
        list[NDArray[float64]] # Test Signals.
    ] = (
        STATE_NAMES,
        [
            fuel_flow_history_floating,
            speed_history_floating,
            pressure_history_floating,
            temperature_history_floating
        ],
        [
            fuel_flow_history_fixed_point_scaled,
            speed_history_fixed_point_scaled,
            pressure_history_fixed_point_scaled,
            temperature_history_fixed_point_scaled
        ]
    )

    # -> Statistical Evaluation (MAE, ABS-MAX, MSE, RMSE, SQNR).
    for state_name, floating, fixed_point in zip(*state_floating_fixed, strict = True):
        floating_fixed_calculated_metrics: CalculatedMetrics = MetricsCalculator.calculate_metrics(
            arr_true = floating,
            arr_pred = fixed_point
        )

        MetricsCalculator.print_metrics(
            state_name = state_name,
            calculated_metrics = floating_fixed_calculated_metrics
        )

    # Renders comparative verification waveforms.
    graph_visualizer.run_engine_visualization(
        histories_floating = (
            aircraft_engine_simulator_results_floating.fuel_flow,
            aircraft_engine_simulator_results_floating.speed,
            aircraft_engine_simulator_results_floating.pressure,
            aircraft_engine_simulator_results_floating.temperature,
        ),
        histories_fixed_point_scaled = (
            fuel_flow_history_fixed_point_scaled,
            speed_history_fixed_point_scaled,
            pressure_history_fixed_point_scaled,
            temperature_history_fixed_point_scaled,
        ),
        time_history = aircraft_engine_simulator_results_fixed_point.time,
        show_plots = False
    )

    #* -------------------------------------------------------------------------
    #* [STAGE 11] Domain Fidelity & Physical Realism Verification
    #* -------------------------------------------------------------------------
    # Executes the verifier.
    (   physical_realism_fuel_flow_history,
        physical_realism_speed_history,
        physical_realism_pressure_history,
        physical_realism_temperature_history
    ) = physical_realism_verifier.run_physical_realism_verifier()

    # Scales physical-realism integer LSBs back to physical engineering units for comparison.
    physical_realism_fuel_flow_history_scaled: NDArray[float64] = physical_realism_fuel_flow_history / FIXED_POINT_SCALE_FACTOR
    physical_realism_speed_history_scaled: NDArray[float64] = physical_realism_speed_history / FIXED_POINT_SCALE_FACTOR
    physical_realism_pressure_history_scaled: NDArray[float64] = physical_realism_pressure_history / FIXED_POINT_SCALE_FACTOR
    physical_realism_temperature_history_scaled: NDArray[float64] = physical_realism_temperature_history / FIXED_POINT_SCALE_FACTOR

    # Loads the benchmark reference.
    benchmark_df: DataFrame = pd.read_csv(SR30_BENCHMARK_FILE_PATH)

    benchmark_fuel_flow_scaled: NDArray[float64] = (benchmark_df["fuel_flow"].to_numpy()) / FIXED_POINT_SCALE_FACTOR
    benchmark_speed_scaled: NDArray[float64] = (benchmark_df["speed"].to_numpy()) / FIXED_POINT_SCALE_FACTOR
    benchmark_pressure_scaled: NDArray[float64] = (benchmark_df["pressure"].to_numpy()) / FIXED_POINT_SCALE_FACTOR
    benchmark_temperature_scaled: NDArray[float64] = (benchmark_df["temperature"].to_numpy()) / FIXED_POINT_SCALE_FACTOR

    # Computes numerical physical-realism error residuals.
    print()
    print("Physical Realism Verification Results (SR-30 Benchmark):")

    # Defines the target mapping.
    state_benchmark_realism: tuple[
        list[str], # State Names.
        list[NDArray[float64]], # Reference Signals
        list[NDArray[float64]] # Test Signals.
    ] = (
        STATE_NAMES,
        [
            benchmark_fuel_flow_scaled,
            benchmark_speed_scaled,
            benchmark_pressure_scaled,
            benchmark_temperature_scaled
        ],
        [
            physical_realism_fuel_flow_history_scaled,
            physical_realism_speed_history_scaled,
            physical_realism_pressure_history_scaled,
            physical_realism_temperature_history_scaled
        ]
    )

    # -> Statistical Evaluation (MAE, ABS-MAX, MSE, RMSE, R2).
    for state_name, benchmark, realism in zip(*state_benchmark_realism, strict = True):
        physical_realism_calculated_metrics: CalculatedMetrics = MetricsCalculator.calculate_metrics(
            arr_true = benchmark,
            arr_pred = realism
        )

        MetricsCalculator.print_metrics(
            state_name = state_name,
            calculated_metrics = physical_realism_calculated_metrics
        )

    #* -------------------------------------------------------------------------
    #* [STAGE 12] Hardware Co-Simulation (Firmware, Cocotb & Icarus Verilog)
    #* -------------------------------------------------------------------------
    runner: Runner = get_runner("icarus")

    # Runs the Cocotb simulation for the engine.
    runner.build(
        sources = ENGINE_SRC_FILE_PATHS,
        hdl_toplevel = ENGINE_TOP_MODULE_FILE_NAME,
        includes = [ENGINE_DIR_PATH],
        parameters = ENGINE_COCOTB_PARAMS,
        always = True,
        build_dir = SIM_ENGINE_DIR_PATH
    )
    runner.test(
        hdl_toplevel = ENGINE_TOP_MODULE_FILE_NAME,
        test_module = "test_engine",
        test_dir = TB_DIR_PATH,
        testcase = args.test
    )

    # Runs the Cocotb simulation for the system-on-chip.
    mem_file_path: Path = firmware_builder.build_firmware()

    runner.build(
        sources = SOC_SRC_FILE_PATHS,
        hdl_toplevel = SOC_TOP_MODULE_FILE_NAME,
        includes = [ENGINE_DIR_PATH, SOC_DIR_PATH],
        parameters = SOC_COCOTB_PARAMS,
        always = True,
        build_dir = SIM_SOC_DIR_PATH
    )
    runner.test(
        hdl_toplevel = SOC_TOP_MODULE_FILE_NAME,
        test_module = "test_soc",
        test_dir = TB_DIR_PATH,
        testcase = args.test
    )

    # Visualizes the SoC testbench results.
    graph_visualizer.run_soc_visualization(
        soc_smoke_test_results_file_path = SOC_SMOKE_TEST_RESULTS_FILE_PATH,
        simulation_step = cfg.simulation.simulation_step,
        fractional_bit_width = cfg.representation.fractional_bit_width,
        target_speed = cfg.controller.target_speed,
        show_plots = False
    )

    #* -------------------------------------------------------------------------
    #* [STAGE 13] Automated Vivado Synthesis & Timing Closure (OOC)
    #* -------------------------------------------------------------------------
    vivado_path: Path

    # Binary search clock frequency sweep.
    if args.sweep is not None:
        if len(args.sweep) == 2:
            adjusted_low_period_ns: float = float(min(args.sweep))
            adjusted_high_period_ns: float = float(max(args.sweep))
        elif len(args.sweep) == 0:
            adjusted_low_period_ns = cfg.synthesis.sweep_low_period
            adjusted_high_period_ns = cfg.synthesis.sweep_high_period
        else:
            parser.error(
                message="--sweep accepts either 0 arguments (using defaults) or exactly 2 bounds: LOW HIGH in [ns]."
            )

        print()
        print(f"Calculating maximum frequency across period bounds [{adjusted_low_period_ns}, {adjusted_high_period_ns}] ns...")

        best_synthesizable_period: float = adjusted_high_period_ns
        best_wns: float = -np.inf

        while (adjusted_high_period_ns - adjusted_low_period_ns) > 0.100:
            test_period_ns: float = round(((adjusted_high_period_ns + adjusted_low_period_ns) / 2), 3)
            vivado_path = executable_locater.locate_vivado_executable()

            wns: float = synthesis_runner.run_synthesis(
                target_period_ns=test_period_ns,
                should_update_readme=False,
                vivado_path=vivado_path,
            )

            if wns >= 0.000:
                adjusted_high_period_ns = test_period_ns
                best_synthesizable_period = test_period_ns
                best_wns = wns
            else:
                adjusted_low_period_ns = test_period_ns

            print(f"-> Period: {test_period_ns} & WNS: {wns}")

        # Final benchmark implementation run updating README.md.
        final_sweep_wns = synthesis_runner.run_synthesis(
            target_period_ns=best_synthesizable_period,
            should_update_readme=True,
            vivado_path=vivado_path,
        )

        print()
        print(f" --> Best (Shortest) Period: {best_synthesizable_period} ns | Best (Lowest) WNS: {best_wns} ns")

    # Single Out-of-Context synthesis target run.
    elif args.synth is not None:
        target_period: float = args.synth
        print()
        print(f"Running single Out-of-Context synthesis at target period: {target_period} ns...")

        vivado_path = executable_locater.locate_vivado_executable()

        synth_wns = synthesis_runner.run_synthesis(
            target_period_ns=target_period,
            should_update_readme=True,
            vivado_path=vivado_path,
        )