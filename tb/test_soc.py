
#* tb/test_soc.py

#* ======= Libraries =======
# ------- Natives.
from dataclasses import dataclass
from pathlib import Path
from typing import Any

# ------- Externals. -------
import cocotb

from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

# ------- Custom. -------
from scripts.utils.load_json import load_json

#* ======= Config System-on-Chip Tester Dataclass =======
@dataclass(frozen = True, slots = True)
class CfgSocTester:
    smoke_test_fuel_flow: float

#* ======= System-on-Chip Tester Class =======
class SocTester:
    def __init__(
            self,
            cfg_soc_tester: CfgSocTester
    ) -> None:
        self._cfg: CfgSocTester = cfg_soc_tester

    async def run_smoke_test(
            self,
            dut: Any
    ) -> None:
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

        # Lets the simulation run for enouch clock cycles for PicoRV32 to:
        #   - fetches 7 instructions,
        #   - writes to the engine,
        #   - ticks a few '1ms' engine steps.
        await ClockCycles(
            signal = dut.s_axi_aclk,
            num_cycles = 250
        )

        # Verifies outputs.
        assert (int(dut.trap.value) == 0), \
            f"CPU did not booted cleanly, it hit an illegal instruction (trap: {int(dut.trap.value)})."
        dut._log.info(msg = f"CPU booted cleanly without hitting an illegal instruction (trap: {int(dut.trap.value)}).")

        assert (int(dut.current_fuel_flow.value) == (50 << 16)), \
            f"CPU failed to write 50 kg/h across the AXI interconnect (current_fuel_flow: {int(dut.current_fuel_flow.value)})."
        dut._log.info(msg = f"CPU successfully wrote 50 kg/h accross the AXI interconnect (current_fuel_flow: {int(dut.current_fuel_flow.value)}).")

        assert (int(dut.current_speed.value) > 0), \
            f"Engine failed to ignite, thus couldn't start spinning up (current_speed: {int(dut.current_speed.value)})."
        dut._log.info(msg = f"Engine ignited and started spinning up (current_speed: {int(dut.current_speed.value)}).")

#* ======= Cocotb Test Entry Point =======
@cocotb.test()
async def test_engine_smoke(dut: Any) -> None:
    # Loads the config file.
    cfg: dict[str, Any] = load_json(json_file_path = Path(__file__).resolve().parent / "cfg.json")

    # Extracts the current file parameters from the JSON file.
    active_file_name: str =  Path(__file__).stem
    active_file_cfg: dict[str, Any] = cfg[active_file_name]
    cfg_soc_tester = CfgSocTester(**active_file_cfg)
    soc_tester = SocTester(cfg_soc_tester = cfg_soc_tester)

    await soc_tester.run_smoke_test(dut = dut)