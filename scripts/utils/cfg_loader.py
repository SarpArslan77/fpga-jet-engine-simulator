
#* scripts/python/config_loader.py

#* ======= Libraries =======
# ------- Natives. -------
import tomllib

from dataclasses import dataclass
from functools import partial
from pathlib import Path
from typing import Any

# ------- Custom. -------
from scripts.utils.quantize import quantize_float

#* ======= Data Class Initializations =======
@dataclass(frozen = True, slots = True)
class RepresentationCfg:
    """
    Configuration parameters defining fixed-point binary representation bit widths.

    Specifies integer and fractional bit boundaries for fixed-point quantization,
    ensuring standard 32-bit wordlength constraints compatible with the AXI4-Lite
    register bus interface.

    Attributes:
        int_bit_width (int): Number of bits allocated for the integer part, including sign.
        fractional_bit_width (int): Number of bits allocated for the fractional resolution.
    """
    int_bit_width: int
    fractional_bit_width: int

    def __post_init__(self) -> None:
        """
        Validates bit-width allocations and total word length constraints.

        Raises:
            ValueError: If int_bit_width or fractional_bit_width is non-positive,
                or if the total bit width does not equal 32 bits.

        Returns:
            None
        """
        if self.int_bit_width <= 0:
            raise ValueError(
                f"int_bit_width must be positive, got {self.int_bit_width}"
            )

        if self.fractional_bit_width <= 0:
            raise ValueError(
                f"fractional_bit_width must be positive, got {self.fractional_bit_width}"
            )

        total_width = self.int_bit_width + self.fractional_bit_width
        if total_width != 32:
            raise ValueError(
                f"Total word length must equal 32 bits for AXI4-Lite CSR, got {total_width}"
            )

@dataclass(frozen = True, slots = True)
class SimulationCfg:
    """
    Configuration parameters governing the discrete numerical simulation duration and step size.

    Defines the discrete Euler solver integration interval and total simulation
    run time across both software reference models and hardware verification runs.

    Attributes:
        simulation_step (float): Discrete integration time step (dt) in seconds [s].
        total_simulation_time (float): Total physical duration of the simulation in seconds [s].
    """
    simulation_step: float
    total_simulation_time: float

    def __post_init__(self) -> None:
        """
        Validates numerical simulation time-step and total duration constraints.

        Raises:
            ValueError: If simulation_step is non-positive or if total_simulation_time
                is less than or equal to simulation_step.

        Returns:
            None
        """
        if self.simulation_step <= 0.0:
            raise ValueError(
                f"simulation_step (dt) must be strictly positive, got {self.simulation_step}"
            )

        if self.total_simulation_time <= self.simulation_step:
            raise ValueError(
                f"total_simulation_time ({self.total_simulation_time}) must be greater than step size ({self.simulation_step})"
            )

@dataclass(frozen = True, slots = True)
class AmbientCfg:
    """
    Configuration parameters representing baseline atmospheric environmental conditions.

    Stores continuous physical constants and pre-quantized fixed-point representations
    for baseline ambient air pressure and air temperature.

    Attributes:
        ambient_pressure (float): Baseline atmospheric air pressure in kilopascals [kPa].
        ambient_pressure_quantized (int): Quantized ambient air pressure in raw fixed-point LSBs.
        ambient_temperature (float): Baseline ambient air temperature in degrees Celsius [°C].
        ambient_temperature_quantized (int): Quantized ambient temperature in raw fixed-point LSBs.
    """
    ambient_pressure: float
    ambient_pressure_quantized: int
    ambient_temperature: float
    ambient_temperature_quantized: int

    def __post_init__(self) -> None:
        """
        Validates physical plausibility of environmental atmospheric values.

        Raises:
            ValueError: If ambient_pressure is non-positive or if ambient_temperature
                is at or below absolute zero (-273.15 °C).

        Returns:
            None
        """
        if self.ambient_pressure <= 0.0:
            raise ValueError(
                f"ambient_pressure must be physically positive, got {self.ambient_pressure} kPa"
            )

        if self.ambient_temperature <= -273.15:
            raise ValueError(
                f"ambient_temperature must be above absolute zero (-273.15 °C), got {self.ambient_temperature} °C"
            )

@dataclass(frozen = True, slots = True)
class InertiaCfg:
    """
    Configuration parameters governing physical inertia and aerodynamic time constants.

    Stores continuous time lag constants and pre-calculated division-free discrete
    integration factors (dt / tau) that eliminate hardware dividers in RTL integration stages.

    Attributes:
        rotor_inertial_time_const (float): Spool mechanical lag time constant (tau_N) in seconds [s].
        pre_calculated_rotor_inertial_time_const_quantized (int): Pre-calculated discrete rotor factor in LSBs.
        pressure_volume_time_const (float): Compressor pneumatic lag time constant (tau_P) in seconds [s].
        pre_calculated_pressure_volume_time_const_quantized (int): Pre-calculated discrete pressure factor in LSBs.
        thermal_time_const (float): Exhaust gas thermal lag time constant (tau_T) in seconds [s].
        pre_calculated_thermal_time_const_quantized (int): Pre-calculated discrete thermal factor in LSBs.
        settling_band (float): Dimensionless steady-state error tolerance band (e.g., 0.2 for 20%)
            used to evaluate transient decay hold durations (-tau * ln(band)).
    """
    rotor_inertial_time_const: float
    pre_calculated_rotor_inertial_time_const_quantized: int

    pressure_volume_time_const: float
    pre_calculated_pressure_volume_time_const_quantized: int

    thermal_time_const: float
    pre_calculated_thermal_time_const_quantized: int

    settling_band: float

    def __post_init__(self) -> None:
        """
        Validates that physical time constants are positive and settling band is bounded.

        Raises:
            ValueError: If rotor_inertial_time_const, pressure_volume_time_const,
                or thermal_time_const is non-positive, or if settling_band is not
                strictly between 0.0 and 1.0.

        Returns:
            None
        """
        if self.rotor_inertial_time_const <= 0.0:
            raise ValueError(
                f"rotor_inertial_time_const (tau_N) must be > 0.0, got {self.rotor_inertial_time_const}"
            )

        if self.pressure_volume_time_const <= 0.0:
            raise ValueError(
                f"pressure_volume_time_const (tau_P) must be > 0.0, got {self.pressure_volume_time_const}"
            )

        if self.thermal_time_const <= 0.0:
            raise ValueError(
                f"thermal_time_const (tau_T) must be > 0.0, got {self.thermal_time_const}"
            )

        if not (0.0 < self.settling_band < 1.0):
            raise ValueError(
                f"settling_band must be strictly between 0.0 and 1.0, got {self.settling_band}"
            )

@dataclass(frozen = True, slots = True)
class GainCfg:
    """
    Configuration parameters defining physical thermodynamic transfer gains.

    Holds scaling coefficients and quantized fixed-point multipliers that convert
    actuator fuel flow and spool rotation into aerodynamic pressures and thermal outputs,
    including the active combustion flameholding baseline offset.

    Attributes:
        speed_gain_coeff (float): Speed gain coefficient (K_N) mapping fuel to target speed [% / (kg/h)].
        speed_gain_coeff_quantized (int): Quantized speed gain coefficient in raw LSBs.
        compressor_pressure_gain (float): Pressure gain (K_P) mapping speed squared to pressure [kPa / %²].
        compressor_pressure_gain_quantized (int): Quantized compressor pressure gain in raw LSBs.
        combustion_heat_gain (float): Combustion heat gain (K_heat) mapping fuel to heat [°C / (kg/h)].
        combustion_heat_gain_quantized (int): Quantized combustion heat gain in raw LSBs.
        mass_overflow_cooling_gain (float): Airflow cooling gain (K_cool) mapping speed to cooling [°C / %].
        mass_overflow_cooling_gain_quantized (int): Quantized airflow cooling gain in raw LSBs.
        combustion_base_temperature (float): Active combustion flameholding base temperature (T_comb_base) [°C].
        combustion_base_temperature_quantized (int): Quantized combustion base temperature in raw LSBs.
    """
    speed_gain_coeff: float
    speed_gain_coeff_quantized: int

    compressor_pressure_gain: float
    compressor_pressure_gain_quantized: int

    combustion_heat_gain: float
    combustion_heat_gain_quantized: int

    mass_overflow_cooling_gain: float
    mass_overflow_cooling_gain_quantized: int

    combustion_base_temperature: float
    combustion_base_temperature_quantized: int

    def __post_init__(self) -> None:
        """
        Validates that all physical thermodynamic gain coefficients and offsets are strictly positive.

        Raises:
            ValueError: If any gain coefficient or the combustion base temperature is non-positive.

        Returns:
            None
        """
        if self.speed_gain_coeff <= 0.0:
            raise ValueError(
                f"speed_gain_coeff must be > 0.0, got {self.speed_gain_coeff}"
            )

        if self.compressor_pressure_gain <= 0.0:
            raise ValueError(
                f"compressor_pressure_gain must be > 0.0, got {self.compressor_pressure_gain}"
            )

        if self.combustion_heat_gain <= 0.0:
            raise ValueError(
                f"combustion_heat_gain must be > 0.0, got {self.combustion_heat_gain}"
            )

        if self.mass_overflow_cooling_gain <= 0.0:
            raise ValueError(
                f"mass_overflow_cooling_gain must be > 0.0, got {self.mass_overflow_cooling_gain}"
            )

        if self.combustion_base_temperature <= 0.0:
            raise ValueError(
                f"combustion_base_temperature must be > 0.0, got {self.combustion_base_temperature} °C"
            )

@dataclass(frozen = True, slots = True)
class LimitCfg:
    """
    Configuration parameters establishing safety-critical trip boundaries and physical limits.

    Specifies operational ceilings for rotational speed and exhaust gas temperature,
    used to trigger automatic fuel cut-off and emergency states in the supervisory FSM.

    Attributes:
        max_rotational_speed (float): Maximum safe rotational spool speed limit in percent [%].
        max_rotational_speed_quantized (int): Quantized overspeed safety trip threshold in raw LSBs.
        max_exhaust_gas_temperature (float): Maximum safe exhaust gas temperature in degrees Celsius [°C].
        max_exhaust_gas_temperature_quantized (int): Quantized thermal meltdown threshold in raw LSBs.
    """
    max_rotational_speed: float
    max_rotational_speed_quantized: int

    max_exhaust_gas_temperature: float
    max_exhaust_gas_temperature_quantized: int

    def __post_init__(self) -> None:
        """
        Validates that structural and thermal safety thresholds are strictly positive.

        Raises:
            ValueError: If max_rotational_speed or max_exhaust_gas_temperature is non-positive.

        Returns:
            None
        """
        if self.max_rotational_speed <= 0.0:
            raise ValueError(
                f"max_rotational_speed must be > 0.0, got {self.max_rotational_speed}"
            )

        if self.max_exhaust_gas_temperature <= 0.0:
            raise ValueError(
                f"max_exhaust_gas_temperature must be > 0.0, got {self.max_exhaust_gas_temperature}"
            )

@dataclass(frozen = True, slots = True)
class SynthesisCfg:
    """
    Configuration parameters for AMD/Xilinx Vivado Out-of-Context synthesis and timing sweeps.

    Defines clock constraint periods and frequency interval boundaries used during
    automated Static Timing Analysis (STA) to evaluate timing closure and maximum achievable frequency.

    Attributes:
        synth_target_period (float): Default target clock period constraint in nanoseconds [ns].
        sweep_low_period (float): Lower bound period for binary search frequency sweeping in nanoseconds [ns].
        sweep_high_period (float): Upper bound period for binary search frequency sweeping in nanoseconds [ns].
    """
    synth_target_period: float
    sweep_low_period: float
    sweep_high_period: float

    def __post_init__(self) -> None:
        """
        Validates synthesis timing constraint boundaries and sweep interval consistency.

        Raises:
            ValueError: If any target or sweep period is non-positive, or if
                sweep_high_period is less than or equal to sweep_low_period.

        Returns:
            None
        """
        if self.synth_target_period <= 0.0:
            raise ValueError(
                f"synth_target_period must be > 0.0 ns, got {self.synth_target_period}"
            )

        if self.sweep_low_period <= 0.0:
            raise ValueError(
                f"sweep_low_period must be > 0.0 ns, got {self.sweep_low_period}"
            )

        if self.sweep_high_period <= self.sweep_low_period:
            raise ValueError(
                f"sweep_high_period ({self.sweep_high_period}) must be strictly greater than sweep_low_period ({self.sweep_low_period})"
            )

@dataclass(frozen = True, slots = True)
class RegisterCfg:
    """
    Configuration parameters defining 32-bit AXI4-Lite memory-mapped register address offsets.

    Establishes the byte-level Control and Status Register (CSR) map for telemetry readouts,
    fuel command writes, FSM supervisor control, and fault-injection triggers.

    Attributes:
        addr_control (int): Byte address offset for the Engine Control Register (0x00).
        addr_status (int): Byte address offset for the Engine Safety Status Register (0x04).
        addr_fuel_flow_cmd (int): Byte address offset for Commanded Fuel Flow Register (0x08).
        addr_speed (int): Byte address offset for Rotational Speed Telemetry Register (0x0C).
        addr_pressure (int): Byte address offset for Compressor Pressure Telemetry Register (0x10).
        addr_temperature (int): Byte address offset for Exhaust Gas Temperature Register (0x14).
        addr_fault_injection (int): Byte address offset for Hardware Fault-Injection Register (0x18).
    """
    addr_control: int
    addr_status: int
    addr_fuel_flow_cmd: int
    addr_speed: int
    addr_pressure: int
    addr_temperature: int
    addr_fault_injection: int

    def __post_init__(self) -> None:
        """
        Validates 32-bit (4-byte) alignment and uniqueness across the AXI4-Lite register map.

        Raises:
            ValueError: If any register offset is negative, not aligned to a 4-byte boundary,
                or if duplicate address assignments are detected.

        Returns:
            None
        """
        addresses: list[tuple[str, int]] = [
            ("addr_control", self.addr_control),
            ("addr_status", self.addr_status),
            ("addr_fuel_flow_cmd", self.addr_fuel_flow_cmd),
            ("addr_speed", self.addr_speed),
            ("addr_pressure", self.addr_pressure),
            ("addr_temperature", self.addr_temperature),
            ("addr_fault_injection", self.addr_fault_injection)
        ]

        # Enforces 32-bit (4-byte) boundary alignment.
        for name, addr in addresses:
            if addr < 0 or (addr % 4 != 0):
                raise ValueError(
                    f"Register {name} address (0x{addr:02X}) must be a positive 4-byte aligned offset"
                )

        # Enforces address uniqueness across CSR map.
        addr_values = [addr for _, addr in addresses]
        if len(addr_values) != len(set(addr_values)):
            raise ValueError(
                "Duplicate register addresses detected in RegisterCfg!"
            )

@dataclass(frozen = True, slots = True)
class TbEngineCfg:
    """
    Configuration parameters governing duration limits and timing bounds for engine Cocotb HIL tests.

    Defines execution intervals, timeout bounds, and bus protocol stagger delays for
    functional sanity checks, aerodynamic stall fault injection, thermal runaway monitoring,
    and decoupled AXI4-Lite handshake verification.

    Attributes:
        smoke_test_duration (float): Physical simulation run duration for smoke testing in seconds [s].
        compressor_stall_test_duration (float): Pre-fault run duration for stall injection in seconds [s].
        max_thermal_threshold_cross_duration (float): Maximum allowed timeout duration for thermal trip [s].
        axi_decoupled_delay_cycles (int): Deliberate bus clock cycle delay injected between decoupled
            write address (AW) and write data (W) phases [clock cycles].
    """
    smoke_test_duration: float
    compressor_stall_test_duration: float
    max_thermal_threshold_cross_duration: float
    axi_decoupled_delay_cycles: int

    def __post_init__(self) -> None:
        """
        Validates that all engine testbench execution durations and cycle delays are strictly positive.

        Raises:
            ValueError: If smoke_test_duration, compressor_stall_test_duration,
                max_thermal_threshold_cross_duration, or axi_decoupled_delay_cycles is non-positive.

        Returns:
            None
        """
        if self.smoke_test_duration <= 0.0:
            raise ValueError(
                f"smoke_test_duration must be positive, got {self.smoke_test_duration}"
            )

        if self.compressor_stall_test_duration <= 0.0:
            raise ValueError(
                f"compressor_stall_test_duration must be positive, got {self.compressor_stall_test_duration}"
            )

        if self.max_thermal_threshold_cross_duration <= 0.0:
            raise ValueError(
                f"max_thermal_threshold_cross_duration must be positive, got {self.max_thermal_threshold_cross_duration}"
            )

        if self.axi_decoupled_delay_cycles <= 0:
            raise ValueError(
                f"axi_decoupled_delay_cycles must be positive, got {self.axi_decoupled_delay_cycles}"
            )

@dataclass(frozen = True, slots = True)
class CalibrationCfg:
    """
    Configuration parameters governing empirical system identification and parameter fitting.

    Defines offline regression hyperparameters used to resolve steady-state collinearity
    and constrain aerodynamic parameter estimation during Ordinary Least Squares (OLS) fitting.

    Attributes:
        cooling_ratio (float): Dimensionless aerodynamic cooling-to-heat ratio (K_cool / K_heat)
            constraining the steady-state thermal energy balance.
    """
    cooling_ratio: float

    def __post_init__(self) -> None:
        """
        Validates that the cooling ratio is bounded within a physically valid range.

        Raises:
            ValueError: If cooling_ratio is not strictly between 0.0 and 1.0.

        Returns:
            None
        """
        if not (0.0 < self.cooling_ratio < 1.0):
            raise ValueError(
                f"cooling_ratio must be strictly between 0.0 and 1.0, got {self.cooling_ratio}"
            )

@dataclass(frozen = True, slots = True)
class MemoryCfg:
    """
    Configuration parameters governing the System-on-Chip (SoC) memory subsystem.

    Defines the physical byte capacity and firmware initialization image path for
    the on-chip AXI4-Lite Block RAM module.

    Attributes:
        mem_size_bytes (int): Total allocated memory capacity in bytes (must be a
            4-byte aligned power of two, e.g., 16384 for 16 KB).
        mem_init_hex_file_name (str): Filename or path to the hexadecimal firmware image
            loaded via $readmemh (empty string for uninitialized scratchpad RAM).
    """
    mem_size_bytes: int
    mem_init_hex_file_name: str

    def __post_init__(self) -> None:
        """
        Validates hardware memory sizing alignment and firmware image path formatting.

        Raises:
            ValueError: If mem_size_bytes is non-positive, not 4-byte aligned, not a
                power of two, or if mem_init_hex_file_name is malformed.

        Returns:
            None
        """
        if self.mem_size_bytes <= 0:
            raise ValueError(
                f"mem_size_bytes must be strictly positive, got {self.mem_size_bytes}"
            )

        if self.mem_size_bytes % 4 != 0:
            raise ValueError(
                f"mem_size_bytes ({self.mem_size_bytes}) must be 4-byte (32-bit word) aligned"
            )

        if (self.mem_size_bytes & (self.mem_size_bytes - 1)) != 0:
            raise ValueError(
                f"mem_size_bytes ({self.mem_size_bytes}) must be a power of two for hardware addressing"
            )

        if self.mem_init_hex_file_name != "":
            if not self.mem_init_hex_file_name.strip() or (self.mem_init_hex_file_name != self.mem_init_hex_file_name.strip()):
                raise ValueError(
                    f"mem_init_hex_file_name must not be whitespace or contain leading/trailing spaces, got '{self.mem_init_hex_file_name}'"
                )

            if not self.mem_init_hex_file_name.endswith((".mem", ".hex")):
                raise ValueError(
                    f"mem_init_hex_file_name must have a '.mem' or '.hex' extension, got '{self.mem_init_hex_file_name}'"
                )

@dataclass(frozen = True, slots = True)
class ControllerCfg:
    """
    Configuration parameters for the bare-metal C FADEC PI speed governor.

    Stores continuous floating-point control gains, actuator saturation limits,
    and target speed setpoints alongside their pre-quantized fixed-point integer
    representations, as well as the discrete control loop period.

    Attributes:
        proportional_gain (float): Continuous proportional gain (K_p) [(kg/h) / %].
        proportional_gain_quantized (int): Quantized proportional gain in raw LSBs.
        integral_gain (float): Discrete-time integral gain (K_i * dt_ctrl) [(kg/h) / %].
        integral_gain_quantized (int): Quantized integral gain in raw LSBs.
        min_fuel_flow (float): Lower actuator saturation bound [kg/h].
        min_fuel_flow_quantized (int): Quantized lower fuel flow bound in raw LSBs.
        max_fuel_flow (float): Upper actuator saturation bound [kg/h].
        max_fuel_flow_quantized (int): Quantized upper fuel flow bound in raw LSBs.
        target_speed (float): Closed-loop rotational speed setpoint [%].
        target_speed_quantized (int): Quantized target speed setpoint in raw LSBs.
        control_step (float): Discrete FADEC control loop sample period (dt_ctrl) [s].
    """
    proportional_gain: float
    proportional_gain_quantized: int

    integral_gain: float
    integral_gain_quantized: int

    min_fuel_flow: float
    min_fuel_flow_quantized: int

    max_fuel_flow: float
    max_fuel_flow_quantized: int

    target_speed: float
    target_speed_quantized: int

    control_step: float

    def __post_init__(self) -> None:
        if self.proportional_gain < 0.0:
            raise ValueError(
                f"Proportional gain must be non-negative, got {self.proportional_gain}"
            )
        if self.integral_gain < 0.0:
            raise ValueError(
                f"Integral gain must be non-negative, got {self.integral_gain}"
            )
        if self.min_fuel_flow < 0.0:
            raise ValueError(
                f"Minimum fuel flow must be non-negative, got {self.min_fuel_flow}"
            )
        if self.max_fuel_flow <= self.min_fuel_flow:
            raise ValueError(
                f"Maximum fuel flow ({self.max_fuel_flow}) must exceed minimum fuel flow ({self.min_fuel_flow})"
            )
        if self.target_speed < 0.0:
            raise ValueError(
                f"Target speed must be non-negative, got {self.target_speed}"
            )
        if self.control_step <= 0.0:
            raise ValueError(
                f"Control step must be positive, got {self.control_step}"
            )

@dataclass(frozen = True, slots = True)
class TbSocCfg:
    """
    Configuration parameters governing System-on-Chip (SoC) Cocotb verification tests.

    Defines reference fuel flow thresholds for end-to-end RISC-V + Engine hardware-in-the-loop co-simulation
    tests.

    Attributes:
        smoke_test_fuel_flow (float): Baseline fuel flow rate during open-loop smoke tests [kg/h].
    """
    smoke_test_fuel_flow: float

    def __post_init__(self) -> None:
        """
        Validates SoC testbench fuel flow bounds.

        Raises:
            ValueError: If smoke_test_fuel_flow is non-positive.

        Returns:
            None
        """
        if self.smoke_test_fuel_flow <= 0.0:
            raise ValueError(
                f"smoke_test_fuel_flow must be positive, got {self.smoke_test_fuel_flow}"
            )

@dataclass(frozen = True, slots = True)
class SystemCfg:
    """
    Unified top-level system configuration container for the jet engine digital twin.

    Aggregates all validated subsystem dataclasses into a Central Single Source of
    Truth (CSST) coordinating mathematical models, hardware RTL synthesis, and verification.

    Attributes:
        representation (RepresentationCfg): Fixed-point arithmetic bit-width configurations.
        simulation (SimulationCfg): Discrete solver step size and total execution duration.
        ambient (AmbientCfg): Atmospheric air pressure and temperature baselines.
        inertia (InertiaCfg): Mechanical, pneumatic, and thermal time constants.
        gain (GainCfg): Aerodynamic, combustion, and cooling transfer gains.
        limit (LimitCfg): Overspeed and thermal meltdown safety trip thresholds.
        synthesis (SynthesisCfg): Vivado synthesis target clock constraints and sweep bounds.
        register (RegisterCfg): AXI4-Lite memory-mapped register address offsets.
        tb_engine (TbEngineCfg): Engine co-simulation execution bounds and test timeouts.
        tb_soc (TbSocCfg): SoC co-simulation parameters and telemetry export paths.
        calibration (CalibrationCfg): Offline empirical system identification hyperparameters.
        memory (MemoryCfg): Memory attributes for its modules in system-on-chip architecture.
        controller (ControllerCfg): Controller boundaries and PI-formula coefficients.
    """
    representation: RepresentationCfg
    simulation: SimulationCfg
    ambient: AmbientCfg
    inertia: InertiaCfg
    gain: GainCfg
    limit: LimitCfg
    synthesis: SynthesisCfg
    register: RegisterCfg
    tb_engine: TbEngineCfg
    tb_soc: TbSocCfg
    calibration: CalibrationCfg
    memory: MemoryCfg
    controller: ControllerCfg

    def __post_init__(self) -> None:
        """
        Validates cross-subsystem dependencies and physical consistency rules.

        Raises:
            ValueError: If the maximum compressor temperature limit does not strictly
                exceed the ambient environmental temperature.

        Returns:
            None
        """
        # Cross-validation: Safety limit must exceed ambient condition.
        if (
            self.limit.max_exhaust_gas_temperature
            <= self.ambient.ambient_temperature
        ):
            raise ValueError(
                f"max_exhaust_gas_temperature ({self.limit.max_exhaust_gas_temperature} °C) "
                f"must be strictly greater than ambient_temperature ({self.ambient.ambient_temperature} °C)"
            )

#* ======= Config Loader Class =======
class CfgLoader:
    """
    Configuration parser, schema validator, and Central Single Source of Truth (CSST) factory.

    Parses the project-wide configuration file (config.toml), enforces strict schema key
    auditing to catch unmapped or misspelled parameters, computes pre-scaled fixed-point
    LSB representations, and populates strongly typed dataclasses for software and hardware pipelines.
    """
    def __init__(self) -> None:
        """
        Initializes the ConfigLoader instance.

        Returns:
            None
        """
        pass

    def _validate_config_keys(
                self,
                config: dict[str, Any]
        ) -> None:
            """
            Validates config.toml against predefined schemas to detect unmapped or extraneous keys.

            Performs root-table and parameter-level key comparisons using set differences.
            Prevents silent omission of misspelled, deprecated, or unexpected calibration parameters
            in compliance with DO-254 / ISO 26262 safety-critical validation requirements.

            Args:
                config (dict[str, Any]): Raw dictionary parsed directly from config.toml.

            Raises:
                ValueError: If unrecognized root tables or sub-table attributes are detected.

            Returns:
                None
            """
            # -> Schema Definitions.
            subclass_schemas: dict[str, set[str]] = {
                "representation": {
                    "int_bit_width",
                    "fractional_bit_width"
                },
                "simulation": {
                    "simulation_step",
                    "total_simulation_time"
                },
                "ambient": {
                    "ambient_pressure",
                    "ambient_temperature"
                },
                "inertia": {
                    "rotor_inertial_time_const",
                    "pressure_volume_time_const",
                    "thermal_time_const",
                    "settling_band"
                },
                "gain": {
                    "speed_gain_coeff",
                    "compressor_pressure_gain",
                    "combustion_heat_gain",
                    "mass_overflow_cooling_gain",
                    "combustion_base_temperature"
                },
                "limit": {
                    "max_rotational_speed",
                    "max_exhaust_gas_temperature"
                },
                "synthesis": {
                    "synth_target_period",
                    "sweep_low_period",
                    "sweep_high_period"
                },
                "register": {
                    "addr_control",
                    "addr_status",
                    "addr_fuel_flow_cmd",
                    "addr_speed",
                    "addr_pressure",
                    "addr_temperature",
                    "addr_fault_injection"
                },
                "tb_engine": {
                    "smoke_test_duration",
                    "compressor_stall_test_duration",
                    "max_thermal_threshold_cross_duration",
                    "axi_decoupled_delay_cycles"
                },
                "calibration": {
                    "cooling_ratio"
                },
                "memory": {
                    "mem_size_bytes",
                    "mem_init_hex_file_name"
                },
                "controller": {
                    "proportional_gain",
                    "integral_gain",
                    "min_fuel_flow",
                    "max_fuel_flow",
                    "target_speed",
                    "control_step"
                },
                "tb_soc": {
                    "smoke_test_fuel_flow"
                }
            }

            # Tracks all encountered diagnostic error messages.
            errors: list[str] = []

            # -> Root Table Validation.
            expected_root_tables: set[str] = set(subclass_schemas.keys())
            actual_root_tables: set[str] = set(config.keys())
            extra_root_tables: set[str] = actual_root_tables - expected_root_tables

            if extra_root_tables:
                errors.append(f"Root: Unrecognized tables: {sorted(extra_root_tables)}")

            # -> Sub-Table Parameter Validation
            for table_name, expected_keys in subclass_schemas.items():
                table_content = config.get(table_name)

                if isinstance(table_content, dict):
                    actual_keys: set[str] = set(table_content.keys())
                    extra_keys: set[str] = actual_keys - expected_keys

                    if extra_keys:
                        errors.append(f"[{table_name}]: Unrecognized attributes: {sorted(extra_keys)}")

            # Raises validation exception if unmapped keys were detected.
            if errors:
                formatted_errors: str = "\n  - ".join(errors)

                raise ValueError(
                    f"Schema validation failed! Unmapped attributes detected in config.toml:\n  - {formatted_errors}"
                )

    def _init_representation(
            self,
            cfg: dict[str, Any]
    ) -> RepresentationCfg:
        """
        Constructs and validates the fixed-point representation configuration.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.

        Returns:
            RepresentationCfg: Validated fixed-point word-length configuration.
        """
        return RepresentationCfg(
            int_bit_width = cfg["representation"]["int_bit_width"],
            fractional_bit_width = cfg["representation"]["fractional_bit_width"]
        )

    def _init_simulation(
            self,
            cfg: dict[str, Any]
    ) -> SimulationCfg:
        """
        Constructs and validates the numerical simulation timing configuration.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.

        Returns:
            SimulationCfg: Validated discrete step size and total duration settings.
        """
        return SimulationCfg(
            simulation_step = cfg["simulation"]["simulation_step"],
            total_simulation_time = cfg["simulation"]["total_simulation_time"]
        )

    def _init_ambient(
            self,
            cfg: dict[str, Any],
            quantize_float_partial: partial[int]
    ) -> AmbientCfg:
        """
        Constructs, quantizes, and validates the ambient environmental conditions.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.
            quantize_float_partial (partial[int]): Pre-configured fixed-point quantization helper.

        Returns:
            AmbientCfg: Validated continuous and quantized ambient pressure/temperature values.
        """
        AMBIENT_PRESSURE: float = cfg["ambient"]["ambient_pressure"]
        AMBIENT_PRESSURE_QUANTIZED: int = quantize_float_partial(AMBIENT_PRESSURE)
        AMBIENT_TEMPERATURE: float = cfg["ambient"]["ambient_temperature"]
        AMBIENT_TEMPERATURE_QUANTIZED: int = quantize_float_partial(AMBIENT_TEMPERATURE)

        return AmbientCfg(
            ambient_pressure = AMBIENT_PRESSURE,
            ambient_pressure_quantized = AMBIENT_PRESSURE_QUANTIZED,
            ambient_temperature = AMBIENT_TEMPERATURE,
            ambient_temperature_quantized = AMBIENT_TEMPERATURE_QUANTIZED
        )

    def _init_inertia(
            self,
            cfg: dict[str, Any],
            simulation_step: float,
            quantize_float_partial: partial[int]
    ) -> InertiaCfg:
        """
        Constructs, pre-calculates, and validates physical inertia time constants.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.
            simulation_step (float): Discrete Euler integration step size (dt) in seconds [s].
            quantize_float_partial (partial[int]): Pre-configured fixed-point quantization helper.

        Returns:
            InertiaCfg: Validated time constants, pre-scaled (dt / tau) factors, and settling band.
        """
        ROTOR_INERTIAL_TIME_CONST: float = cfg["inertia"]["rotor_inertial_time_const"]
        PRE_CALCULATED_ROTOR_INERTIAL_TIME_CONST_QUANTIZED: int = quantize_float_partial(simulation_step / ROTOR_INERTIAL_TIME_CONST)
        PRESSURE_VOLUME_TIME_CONST: float = cfg["inertia"]["pressure_volume_time_const"]
        PRE_CALCULATED_PRESSURE_VOLUME_TIME_CONST_QUANTIZED: int = quantize_float_partial(simulation_step / PRESSURE_VOLUME_TIME_CONST)
        THERMAL_TIME_CONST: float = cfg["inertia"]["thermal_time_const"]
        PRE_CALCULATED_THERMAL_TIME_CONST_QUANTIZED: int = quantize_float_partial(simulation_step / THERMAL_TIME_CONST)

        return InertiaCfg(
            rotor_inertial_time_const = ROTOR_INERTIAL_TIME_CONST,
            pre_calculated_rotor_inertial_time_const_quantized = PRE_CALCULATED_ROTOR_INERTIAL_TIME_CONST_QUANTIZED,
            pressure_volume_time_const = PRESSURE_VOLUME_TIME_CONST,
            pre_calculated_pressure_volume_time_const_quantized = PRE_CALCULATED_PRESSURE_VOLUME_TIME_CONST_QUANTIZED,
            thermal_time_const = THERMAL_TIME_CONST,
            pre_calculated_thermal_time_const_quantized = PRE_CALCULATED_THERMAL_TIME_CONST_QUANTIZED,
            settling_band = cfg["inertia"]["settling_band"]
        )

    def _init_gain(
            self,
            cfg: dict[str, Any],
            quantize_float_partial: partial[int]
    ) -> GainCfg:
        """
        Constructs, quantizes, and validates thermodynamic transfer gain coefficients.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.
            quantize_float_partial (partial[int]): Pre-configured fixed-point quantization helper.

        Returns:
            GainCfg: Validated continuous and quantized engine gain parameters.
        """
        SPEED_GAIN_COEFF: float = cfg["gain"]["speed_gain_coeff"]
        SPEED_GAIN_COEFF_QUANTIZED: int = quantize_float_partial(SPEED_GAIN_COEFF)
        COMPRESSOR_PRESSURE_GAIN: float = cfg["gain"]["compressor_pressure_gain"]
        COMPRESSOR_PRESSURE_GAIN_QUANTIZED: int = quantize_float_partial(COMPRESSOR_PRESSURE_GAIN)
        COMBUSTION_HEAT_GAIN: float = cfg["gain"]["combustion_heat_gain"]
        COMBUSTION_HEAT_GAIN_QUANTIZED: int = quantize_float_partial(COMBUSTION_HEAT_GAIN)
        MASS_OVERFLOW_COOLING_GAIN: float = cfg["gain"]["mass_overflow_cooling_gain"]
        MASS_OVERFLOW_COOLING_GAIN_QUANTIZED: int = quantize_float_partial(MASS_OVERFLOW_COOLING_GAIN)
        COMBUSTION_BASE_TEMPERATURE: float = cfg["gain"]["combustion_base_temperature"]
        COMBUSTION_BASE_TEMPERATURE_QUANTIZED: int = quantize_float_partial(COMBUSTION_BASE_TEMPERATURE)

        return GainCfg(
            speed_gain_coeff = SPEED_GAIN_COEFF,
            speed_gain_coeff_quantized = SPEED_GAIN_COEFF_QUANTIZED,
            compressor_pressure_gain = COMPRESSOR_PRESSURE_GAIN,
            compressor_pressure_gain_quantized = COMPRESSOR_PRESSURE_GAIN_QUANTIZED,
            combustion_heat_gain = COMBUSTION_HEAT_GAIN,
            combustion_heat_gain_quantized = COMBUSTION_HEAT_GAIN_QUANTIZED,
            mass_overflow_cooling_gain = MASS_OVERFLOW_COOLING_GAIN,
            mass_overflow_cooling_gain_quantized = MASS_OVERFLOW_COOLING_GAIN_QUANTIZED,
            combustion_base_temperature = COMBUSTION_BASE_TEMPERATURE,
            combustion_base_temperature_quantized = COMBUSTION_BASE_TEMPERATURE_QUANTIZED
        )

    def _init_limit(
            self,
            cfg: dict[str, Any],
            quantize_float_partial: partial[int]
    ) -> LimitCfg:
        """
        Constructs, quantizes, and validates safety-critical operational trip thresholds.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.
            quantize_float_partial (partial[int]): Pre-configured fixed-point quantization helper.

        Returns:
            LimitCfg: Validated continuous and quantized overspeed and over-temperature limits.
        """
        MAX_ROTATIONAL_SPEED: float = cfg["limit"]["max_rotational_speed"]
        MAX_ROTATIONAL_SPEED_QUANTIZED: int = quantize_float_partial(MAX_ROTATIONAL_SPEED)
        MAX_EXHAUST_GAS_TEMPERATURE: float = cfg["limit"]["max_exhaust_gas_temperature"]
        MAX_EXHAUST_GAS_TEMPERATURE_QUANTIZED: int = quantize_float_partial(MAX_EXHAUST_GAS_TEMPERATURE)

        return LimitCfg(
            max_rotational_speed = MAX_ROTATIONAL_SPEED,
            max_rotational_speed_quantized = MAX_ROTATIONAL_SPEED_QUANTIZED,
            max_exhaust_gas_temperature = MAX_EXHAUST_GAS_TEMPERATURE,
            max_exhaust_gas_temperature_quantized = MAX_EXHAUST_GAS_TEMPERATURE_QUANTIZED
        )

    def _init_synthesis(
            self,
            cfg: dict[str, Any]
    ) -> SynthesisCfg:
        """
        Constructs and validates Vivado Out-of-Context synthesis timing constraints.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.

        Returns:
            SynthesisCfg: Validated target clock period and frequency sweep bounds.
        """
        return SynthesisCfg(
            synth_target_period = cfg["synthesis"]["synth_target_period"],
            sweep_low_period = cfg["synthesis"]["sweep_low_period"],
            sweep_high_period = cfg["synthesis"]["sweep_high_period"]
        )

    def _init_register(
            self,
            cfg: dict[str, Any]
    ) -> RegisterCfg:
        """
        Constructs and validates the AXI4-Lite memory-mapped CSR address offsets.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.

        Returns:
            RegisterCfg: Validated 4-byte aligned register address map.
        """
        return RegisterCfg(
            addr_control = cfg["register"]["addr_control"],
            addr_status = cfg["register"]["addr_status"],
            addr_fuel_flow_cmd = cfg["register"]["addr_fuel_flow_cmd"],
            addr_speed = cfg["register"]["addr_speed"],
            addr_pressure = cfg["register"]["addr_pressure"],
            addr_temperature = cfg["register"]["addr_temperature"],
            addr_fault_injection = cfg["register"]["addr_fault_injection"]
        )

    def _init_tb_engine(
            self,
            cfg: dict[str, Any]
    ) -> TbEngineCfg:
        """
        Constructs and validates Cocotb engine Hardware-in-the-Loop testbench parameters.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.

        Returns:
            TbEngineCfg: Validated engine test durations, timeouts, and bus delay cycles.
        """
        return TbEngineCfg(
            smoke_test_duration = cfg["tb_engine"]["smoke_test_duration"],
            compressor_stall_test_duration = cfg["tb_engine"]["compressor_stall_test_duration"],
            max_thermal_threshold_cross_duration = cfg["tb_engine"]["max_thermal_threshold_cross_duration"],
            axi_decoupled_delay_cycles = cfg["tb_engine"]["axi_decoupled_delay_cycles"]
        )

    def _init_calibration(
            self,
            cfg: dict[str, Any]
    ) -> CalibrationCfg:
        """
        Constructs and validates offline empirical system identification hyperparameters.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.

        Returns:
            CalibrationCfg: Validated aerodynamic cooling-to-heat ratio configuration.
        """
        return CalibrationCfg(
            cooling_ratio = cfg["calibration"]["cooling_ratio"]
        )

    def _init_memory(
            self,
            cfg: dict[str, Any]
    ) -> MemoryCfg:
        """
        Constructs and validates the System-on-Chip Block RAM configuration.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.

        Returns:
            MemoryCfg: Validated memory capacity and initialization hex image path.
        """
        return MemoryCfg(
            mem_size_bytes = cfg["memory"]["mem_size_bytes"],
            mem_init_hex_file_name = cfg["memory"]["mem_init_hex_file_name"]
        )

    def _init_controller(
            self,
            cfg: dict[str, Any],
            quantize_float_partial: partial[int]
    ) -> ControllerCfg:
        """
        Constructs, quantizes, and validates the FADEC PI speed governor parameters.

        Args:
            cfg (dict[str, Any]): Parsed dictionary loaded from config.toml.
            quantize_float_partial (partial[int]): Pre-configured fixed-point quantization helper.

        Returns:
            ControllerCfg: Validated continuous and quantized PI gains, limits, and setpoint.
        """
        PROPORTIONAL_GAIN: float = cfg["controller"]["proportional_gain"]
        PROPORTIONAL_GAIN_QUANTIZED: int = quantize_float_partial(PROPORTIONAL_GAIN)
        INTEGRAL_GAIN: float = cfg["controller"]["integral_gain"]
        INTEGRAL_GAIN_QUANTIZED: int = quantize_float_partial(INTEGRAL_GAIN)
        MIN_FUEL_FLOW: float = cfg["controller"]["min_fuel_flow"]
        MIN_FUEL_FLOW_QUANTIZED: int = quantize_float_partial(MIN_FUEL_FLOW)
        MAX_FUEL_FLOW: float = cfg["controller"]["max_fuel_flow"]
        MAX_FUEL_FLOW_QUANTIZED: int = quantize_float_partial(MAX_FUEL_FLOW)
        TARGET_SPEED: float = cfg["controller"]["target_speed"]
        TARGET_SPEED_QUANTIZED: int = quantize_float_partial(TARGET_SPEED)

        return ControllerCfg(
            proportional_gain = PROPORTIONAL_GAIN,
            proportional_gain_quantized = PROPORTIONAL_GAIN_QUANTIZED,
            integral_gain = INTEGRAL_GAIN,
            integral_gain_quantized = INTEGRAL_GAIN_QUANTIZED,
            min_fuel_flow = MIN_FUEL_FLOW,
            min_fuel_flow_quantized = MIN_FUEL_FLOW_QUANTIZED,
            max_fuel_flow = MAX_FUEL_FLOW,
            max_fuel_flow_quantized = MAX_FUEL_FLOW_QUANTIZED,
            target_speed = TARGET_SPEED,
            target_speed_quantized = TARGET_SPEED_QUANTIZED,
            control_step = cfg["controller"]["control_step"],
        )

    def _init_tb_soc(
            self,
            cfg: dict[str, Any]
    ) -> TbSocCfg:
        """
        Loads, validates, and transforms config.toml into a validated SystemCfg instance.

        Args:
            cfg_file_path (Path): Filesystem path to the root config.toml file.

        Raises:
            tomllib.TOMLDecodeError: If config.toml contains invalid TOML syntax.
            ValueError: If unmapped keys or invalid physical parameter ranges are detected.

        Returns:
            SystemCfg: Fully populated, strongly typed central configuration object.
        """
        return TbSocCfg(
            smoke_test_fuel_flow = cfg["tb_soc"]["smoke_test_fuel_flow"]
        )

    def load_cfg (
            self,
            cfg_file_path: Path
    ) -> SystemCfg:
        # ------- Config File Read and Validation. -------
        #? 'rb': Accepts the text streams as a binary file.
        # Reads the file.
        try:
            with open(
                cfg_file_path,
                mode = "rb"
            ) as file:
                cfg: dict[str, Any] = tomllib.load(file)
        except tomllib.TOMLDecodeError as err:
            print(f"Failed to parse config.toml syntax: {err}")
            raise

        # Validates the user-inputted parameters.
        self._validate_config_keys(config = cfg)

        # Defines some helper-parameters from the config file.
        INT_BIT_WIDTH: int = cfg["representation"]["int_bit_width"]
        FRACTIONAL_BIT_WIDTH: int = cfg["representation"]["fractional_bit_width"]

        SIMULATION_STEP: float = cfg["simulation"]["simulation_step"]

        # ------- Dataclass Initializations. -------
        # Pre-binds common keyword arguments.
        quantize_float_partial = partial(
            quantize_float,
            int_bit_width = INT_BIT_WIDTH,
            fractional_bit_width = FRACTIONAL_BIT_WIDTH,
            signed = True
        )

        cfg_dataclasses: dict[str, Any] = {
            "representation": self._init_representation(cfg = cfg),
            "simulation": self._init_simulation(cfg = cfg),
            "ambient": self._init_ambient(
                cfg = cfg,
                quantize_float_partial = quantize_float_partial
            ),
            "inertia": self._init_inertia(
                cfg = cfg,
                simulation_step = SIMULATION_STEP,
                quantize_float_partial = quantize_float_partial
            ),
            "gain": self._init_gain(
                cfg = cfg,
                quantize_float_partial = quantize_float_partial
            ),
            "limit": self._init_limit(
                cfg = cfg,
                quantize_float_partial = quantize_float_partial
            ),
            "synthesis": self._init_synthesis(cfg = cfg),
            "register": self._init_register(cfg = cfg),
            "tb_engine": self._init_tb_engine(cfg = cfg),
            "tb_soc": self._init_tb_soc(cfg = cfg),
            "calibration": self._init_calibration(cfg = cfg),
            "memory": self._init_memory(cfg = cfg),
            "controller": self._init_controller(
                cfg = cfg,
                quantize_float_partial = quantize_float_partial
            )
        }

        return SystemCfg(**cfg_dataclasses)