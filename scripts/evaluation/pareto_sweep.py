#* scripts/evaluation/pareto_sweep.py

#* ======= Libraries =======
# ------- Natives. -------
from pathlib import Path
from dataclasses import dataclass

# ------- Externals. -------
import numpy as np

from numpy import float64
from numpy.typing import NDArray
from pandas import DataFrame

# ------- Customs. -------
from scripts.evaluation.calculate_metrics import CalculatedMetrics, MetricsCalculator
from sim_model.aircraft_engine_simulator_fixed_point import AircraftEngineSimulatorFixedPoint

#* ======= Pareto Sweeper Config Dataclass =======
@dataclass(frozen = True, slots = True)
class CfgParetoSweeper:
    min_int_bit_width: int
    max_int_bit_width: int
    pareto_sweep_results_file_path: Path

#* ======= Pareto Sweeper =======
class ParetoSweeper:
    def __init__(
            self,
            cfg_pareto_sweeper: CfgParetoSweeper,
            aircraft_engine_simulator_fixed_point: AircraftEngineSimulatorFixedPoint
    ) -> None:
        self._cfg: CfgParetoSweeper = cfg_pareto_sweeper
        self._engine_fixed_point: AircraftEngineSimulatorFixedPoint = aircraft_engine_simulator_fixed_point

    def _export_sweep_results(
            self,
            sweep_results: NDArray[float64]
    ) -> None:
        # Defines column names matching the row offset order.
        col_names: list[str] = [
            "int_bit_width",
            "fractional_bit_width",
            "fuel_flow_sqnr",
            "fuel_flow_rmse",
            "speed_sqnr",
            "speed_rmse",
            "pressure_sqnr",
            "pressure_rmse",
            "temperature_sqnr",
            "temperature_rmse"
        ]

        # Converts the 2D array to dataframe.
        df = DataFrame(
            data = sweep_results,
            columns = col_names
        )

        self._cfg.pareto_sweep_results_file_path.parent.mkdir(
            parents = True,
            exist_ok = True
        )

        df.to_csv(
            self._cfg.pareto_sweep_results_file_path,
            index = False
        )

    def run_pareto_sweep(
            self,
            state_names: list[str],
            histories_floating: list[NDArray[float64]]
    ) -> NDArray[float64]:
        # Calculates the number of configurations in the sweep range.
        num_configs: int = self._cfg.max_int_bit_width - self._cfg.min_int_bit_width + 1

        # 2D NumPy array: rows = configurations, cols = [int_bits, frac_bits, plus SQNR & RMSE for the 4 states].
        # 2 metadata columns + (4 states * 2 metrics [SQNR, RMSE]) = 10 columns total.
        metrics_count: int = 2 + (len(state_names) * 2)
        sweep_results_matrix: NDArray[float64] = np.empty(
            (num_configs, metrics_count),
            dtype = float64
        )

        # Loops over all candidate bit widths.
        for row_idx, int_bit_width in enumerate(range(self._cfg.min_int_bit_width, self._cfg.max_int_bit_width+1)):
            # Defines fractional_bit_width FIRST before simulation (fixes NameError).
            fractional_bit_width: int = 32 - int_bit_width

            aircraft_engine_simulator_results_fixed_point = self._engine_fixed_point.run_simulation(
                initial_conditions = (
                    0,
                    self._engine_fixed_point._cfg.ambient_pressure_quantized,
                    self._engine_fixed_point._cfg.ambient_temperature_quantized
                ),
                int_bit_width = int_bit_width,
                fractional_bit_width = fractional_bit_width
            )

            # Scales fixed-point integer LSBs back to physical engineering units.
            fixed_point_scale_factor: int = 2 ** fractional_bit_width

            fuel_flow_history_fixed_point_scaled: NDArray[float64] = (aircraft_engine_simulator_results_fixed_point.fuel_flow / fixed_point_scale_factor).astype(float64)
            speed_history_fixed_point_scaled: NDArray[float64] = (aircraft_engine_simulator_results_fixed_point.speed / fixed_point_scale_factor).astype(float64)
            pressure_history_fixed_point_scaled: NDArray[float64] = (aircraft_engine_simulator_results_fixed_point.pressure / fixed_point_scale_factor).astype(float64)
            temperature_history_fixed_point_scaled: NDArray[float64] = (aircraft_engine_simulator_results_fixed_point.temperature / fixed_point_scale_factor).astype(float64)

            # Computes numerical quantization error residuals.
            print()
            print(f"[Q{int_bit_width}.{fractional_bit_width}] Quantization Verification Results: ")

            state_floating_fixed: tuple[
                list[str], # State Names.
                list[NDArray[float64]], # Reference Signals.
                list[NDArray[float64]] # Test Signals.
            ] = (
                state_names,
                histories_floating,
                [
                    fuel_flow_history_fixed_point_scaled,
                    speed_history_fixed_point_scaled,
                    pressure_history_fixed_point_scaled,
                    temperature_history_fixed_point_scaled
                ]
            )

            # Stores configuration metadata in the first two columns.
            sweep_results_matrix[row_idx, 0] = float(int_bit_width)
            sweep_results_matrix[row_idx, 1] = float(fractional_bit_width)

            # -> Statistical Evaluation (MAE, ABS-MAX, MSE, RMSE, SQNR).
            col_offset: int = 2
            for i, (state_name, floating, fixed_point) in enumerate(zip(*state_floating_fixed, strict = True)):
                calculated_metrics: CalculatedMetrics = MetricsCalculator.calculate_metrics(
                    arr_true = floating,
                    arr_pred = fixed_point
                )

                MetricsCalculator.print_metrics(
                    state_name = state_name,
                    calculated_metrics = calculated_metrics
                )

                # Stores SQNR and RMSE into the respective 2D array columns for this state.
                sweep_results_matrix[row_idx, col_offset + (i * 2)] = calculated_metrics.sqnr
                sweep_results_matrix[row_idx, col_offset + (i * 2) + 1] = calculated_metrics.rmse

        # Saves the results as csv file.
        self._export_sweep_results(sweep_results = sweep_results_matrix)

        return sweep_results_matrix