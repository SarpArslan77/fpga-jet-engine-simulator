
#* tb/test_soc.py

#* ======= Libraries =======
# ------- Natives.
from dataclasses import dataclass
from pathlib import Path
from typing import Any

# ------- Externals. -------
import cocotb
import numpy as np

from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge
from numpy import int64
from numpy.typing import NDArray
from pandas import DataFrame

# ------- Custom. -------
from scripts.utils.load_json import load_json

#* ======= Config System-on-Chip Tester Dataclass =======
@dataclass(frozen = True, slots = True)
class CfgSocTester:
    """
    Configuration dataclass holding SoC verification parameters and telemetry paths.

    Defines simulation step resolution, closed-loop FADEC target setpoints, actuator
    saturation limits, and CSV export paths loaded from the generated testbench JSON.

    Attributes:
        simulation_step (float): Discrete integration step size (dt) in seconds [s].
        settling_duration (float): Duration takes for the telemetrics to settle.
        smoke_test_fuel_flow (float): Baseline fuel flow rate for open-loop smoke tests [kg/h].
        target_speed (int): Closed-loop target rotational speed in raw Q16.16 LSBs.
        target_fuel_flow (int): Expected steady-state fuel flow in raw Q16.16 LSBs.
        max_fuel_flow (float): Upper fuel flow saturation limit [kg/h].
        soc_smoke_test_results_file_path_str (str): Filesystem path for exporting logged SoC telemetry CSV.
    """
    # ------- Simulation. -------
    simulation_step: float
    settling_duration: float

    # ------- Telemetrics. -------
    smoke_test_fuel_flow: float
    target_speed: int
    target_fuel_flow: int
    max_fuel_flow: float

    # ------- Path. -------
    soc_smoke_test_results_file_path_str: str

#* ======= System-on-Chip Tester Class =======
class SocTester:
    """
    Cocotb hardware-in-the-loop verification harness for the RISC-V SoC top module.

    Drives clock and synchronous active-low reset sequences on the PicoRV32-based SoC,
    samples real-time engine telemetry across AXI4-Lite execution, validates closed-loop
    FADEC convergence and fault-free CPU execution, and exports waveform traces to CSV.
    """
    def __init__(
            self,
            cfg_soc_tester: CfgSocTester
    ) -> None:
        """
        Initializes the SocTester verification harness with testbench configurations.

        Args:
            cfg_soc_tester (CfgSocTester): Configuration dataclass specifying simulation
                step size, quantized closed-loop setpoints, limits, and CSV export paths.

        Returns:
            None
        """
        self._cfg: CfgSocTester = cfg_soc_tester

    async def run_smoke_test(
            self,
            dut: Any
    ) -> None:
        """
        Executes an end-to-end closed-loop SoC verification test on the RISC-V + Engine RTL.

        Verification Steps:
        1. Starts a 10 ns clock on s_axi_aclk and applies synchronous active-low reset.
        2. Runs the SoC across the closed-loop settling window, logging rotational speed
           and commanded fuel flow on every 1 ms hardware solver tick (clk_en_1ms).
        3. Asserts the PicoRV32 CPU executed cleanly without trapping (trap == 0).
        4. Verifies rotational speed settled within 1% of target_speed_quantized without
           triggering emergency shutdown (is_engine_broken == 0).
        5. Verifies commanded fuel flow throttled back within 1% of target_fuel_flow_quantized.
        6. Exports logged fuel flow and speed trajectories to CSV.

        Args:
            dut (Any): Handle to the top-level Device Under Test ('soc_top').

        Raises:
            AssertionError: If the CPU traps, the engine breaks or fails to converge to
                the target speed, or fuel flow fails to settle at steady state.

        Returns:
            None
        """
        # Starts a clock.
        Clock(
            dut.s_axi_aclk,
            10,
            "ns"
        ).start()

        # Toggles reset.
        dut.s_axi_aresetn.value = 0
        await ClockCycles(
            signal = dut.s_axi_aclk,
            num_cycles = 5
        )

        dut.s_axi_aresetn.value = 1
        await ClockCycles(
            signal = dut.s_axi_aclk,
            num_cycles = 5
        )

        # Computes the sample count.
        num_samples = int(self._cfg.settling_duration / self._cfg.simulation_step)

        # Creates histories to save speed and fuel flow.
        speed_history: NDArray[int64] = np.empty(
            num_samples,
            int64
        )
        fuel_flow_history: NDArray[int64] = np.empty(
            num_samples,
            int64
        )

        sample_idx: int = 0
        while True:
            await RisingEdge(dut.s_axi_aclk)
            if (dut.inst_aircraft_engine_simulator_top.clk_en_1ms.value == 1):
                speed_history[sample_idx] = int(dut.current_speed.value)
                fuel_flow_history[sample_idx] = int(dut.current_fuel_flow.value)
                sample_idx += 1

                if (sample_idx >= num_samples):
                    break

        # Verifies outputs.
        trap = int(dut.trap.value)
        assert (trap == 0), \
            f"CPU did not booted cleanly, it hit an illegal instruction (trap: {trap})."
        dut._log.info(msg = f"CPU booted cleanly without hitting an illegal instruction (trap: {trap}).")

        final_speed = int(dut.current_speed.value)
        target_speed: float = self._cfg.target_speed
        is_engine_broken = int(dut.is_engine_broken.value)
        assert np.isclose(
            a = final_speed,
            b = target_speed,
            rtol = 1e-2 # [100 * %].
        ) and (is_engine_broken == 0), \
            f"Engine failed to settle around the target speed or broke (target_speed = {target_speed}, final_speed = {final_speed} & is_engine_broken = {is_engine_broken})"
        dut._log.info(msg = f"Engine settled around the target speed without breaking (target_speed = {target_speed}, final_speed = {final_speed} & is_engine_broken = {is_engine_broken}).")

        final_fuel_flow = int(dut.current_fuel_flow.value)
        target_fuel_flow: float = self._cfg.target_fuel_flow
        max_fuel_flow: float = self._cfg.max_fuel_flow
        assert np.isclose(
            a = final_fuel_flow,
            b = target_fuel_flow,
            rtol = 1e-2
        ), \
            f"Fuel flow failed to throttle back down from max ({max_fuel_flow}) to target fuel flow ({target_fuel_flow}) (final_fuel_flow = {final_fuel_flow})."
        dut._log.info(msg = f"Fuel flow throttled back from max ({max_fuel_flow}) to target fuel flow ({target_fuel_flow}) (final_fuel_flow = {final_fuel_flow})")

        # Exports the speed and fuel flow histories.
        soc_smoke_test_results_dir = Path(self._cfg.soc_smoke_test_results_file_path_str).parent
        soc_smoke_test_results_dir.mkdir(
            parents = True,
            exist_ok = True
        )

        df = DataFrame(
            data = {
                "fuel_flow": fuel_flow_history,
                "speed": speed_history
            }
        )

        soc_smoke_test_results_file_path: Path = Path(self._cfg.soc_smoke_test_results_file_path_str)
        soc_smoke_test_results_file_path.parent.mkdir(
            parents = True,
            exist_ok = True
        )

        df.to_csv(
            soc_smoke_test_results_file_path,
            index = False
        )

        return

#* ======= Cocotb Test Entry Point =======
@cocotb.test()
async def test_engine_smoke(dut: Any) -> None:
    """
    Cocotb entry point test case verifying full-stack RISC-V SoC closed-loop control.

    Loads testbench parameters from cfg.json, instantiates the SocTester harness,
    and executes the closed-loop FADEC convergence test on 'soc_top'.

    Args:
        dut (Any): Handle to the top-level synthesizable System-on-Chip module
            ('soc_top') injected by Cocotb.

    Returns:
        None
    """
    # Loads the config file.
    cfg: dict[str, Any] = load_json(json_file_path = Path(__file__).resolve().parent / "cfg.json")

    # Extracts the current file parameters from the JSON file.
    active_file_name: str =  Path(__file__).stem
    active_file_cfg: dict[str, Any] = cfg[active_file_name]
    cfg_soc_tester = CfgSocTester(**active_file_cfg)
    soc_tester = SocTester(cfg_soc_tester = cfg_soc_tester)

    await soc_tester.run_smoke_test(dut = dut)