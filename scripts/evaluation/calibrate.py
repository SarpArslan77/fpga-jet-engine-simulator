
#* scripts/evaluation/calibrate.py

#TODO Fix the under texts.

#? ==============================================================================================
#? SYSTEM IDENTIFICATION & PARAMETER CALIBRATION (SR-30 BENCHMARK)
#? ==============================================================================================
#? In order to calibrate the mathematical transfer gains from experimental steady-state data,
#?   the continuous ODE equilibrium conditions (dx/dt = 0) are solved via Ordinary Least Squares (OLS)
#?   regression through the origin. Decoupled parameter estimation is performed on measured states
#?   to guarantee individual component physical validity and prevent artificial parameter masking.

#* ==============================================================================================
#* 1. ROTATIONAL SPEED GAIN (K_N)
#* ==============================================================================================
#* A) Steady-State Equilibrium Condition:
# 1) Dynamic ODE: dN/dt = (1/tau_N) * (K_N * W_f - N)
# 2) Steady-State Plateau (dN/dt = 0): K_N * W_f - N = 0  -->  N = K_N * W_f
#   where as: N: Measured Rotational Speed [%] & W_f: Commanded Fuel Flow Rate [kg/h].

#* B) 1D Ordinary Least Squares (OLS) Regression Through Origin (0,0):
# 1) Point Residual Error: e_N[i] = N[i] - (K_N * W_f[i])
# 2) Cost Function to Minimize: S(K_N) = sum( (N[i] - K_N * W_f[i])^2 )
# 3) Closed-Form Analytical Solution (dS/dK_N = 0):
#   K_N = sum( W_f[i] * N[i] ) / sum( W_f[i]^2 )
#   Vector Formulation: K_N = dot(W_f, N) / dot(W_f, W_f)

#* C) Model Prediction & Validation:
# 1) Model Prediction: N_est[i] = K_N * W_f[i]
# 2) Error Residuals: e_N[i] = N[i] - N_est[i]
# 3) Fixed-Point Q16.16 Representation: K_N_quantized = round( K_N * (2^16) )
# 4) Physical Constraint Gate: K_N > 0 (strictly positive rotor mechanical gain).


#* ==============================================================================================
#* 2. COMPRESSOR OUTLET PRESSURE GAIN (K_P)
#* ==============================================================================================
#* A) Steady-State Equilibrium Condition:
# 1) Dynamic ODE: dP/dt = (1/tau_P) * (P_amb + K_P * (N^2) - P)
# 2) Steady-State Plateau (dP/dt = 0): P_amb + K_P * (N^2) - P = 0  -->  (P - P_amb) = K_P * (N^2)
#   where as: P: Compressor Pressure [kPa], P_amb: Ambient Pressure [kPa], N: Rotational Speed [%].
# 3) Linear Mapping Substitution: y = (P - P_amb),  x = (N^2)  -->  y = K_P * x

#* B) 1D Ordinary Least Squares (OLS) Regression Through Origin (0,0):
# 1) Point Residual Error: e_P[i] = (P[i] - P_amb) - (K_P * (N[i]^2))
# 2) Cost Function to Minimize: S(K_P) = sum( ( (P[i] - P_amb) - K_P * (N[i]^2) )^2 )
# 3) Closed-Form Analytical Solution (dS/dK_P = 0):
#   K_P = sum( (N[i]^2) * (P[i] - P_amb) ) / sum( (N[i]^2)^2 )
#   Vector Formulation: K_P = dot(N^2, (P - P_amb)) / dot(N^2, N^2)

#* C) Model Prediction & Validation:
# 1) Model Prediction: P_est[i] = P_amb + K_P * (N[i]^2)
# 2) Error Residuals: e_P[i] = P[i] - P_est[i]
# 3) Fixed-Point Q16.16 Representation: K_P_quantized = round( K_P * (2^16) )
# 4) Physical Constraint Gate: K_P > 0 (strictly positive aerodynamic pressure rise).


#* ==============================================================================================
#* 3. EXHAUST GAS TEMPERATURE GAINS (K_heat & K_cool)
#* ==============================================================================================
#* A) Steady-State Equilibrium Condition:
# 1) Dynamic ODE: dT/dt = (1/tau_T) * (T_amb + K_heat * W_f - K_cool * N - T)
# 2) Steady-State Plateau (dT/dt = 0): T_amb + K_heat * W_f - K_cool * N - T = 0
#   Rearranged Equilibrium: (T - T_amb) = K_heat * W_f - K_cool * N
#   where as: T: Measured EGT [°C], T_amb: Ambient Temperature [°C],
#             W_f: Fuel Flow [kg/h], N: Rotational Speed [%].

#* B) Multiple Linear Regression Through Origin (Matrix OLS):
# 1) Linear Matrix System: y = X * beta
#   - Dependent Vector (M x 1): y[i] = T[i] - T_amb
#   - Design Matrix (M x 2):   X = [ W_f , -N ]
#   - Parameter Vector (2 x 1): beta = [ K_heat , K_cool ]^T
# 2) Cost Function to Minimize: S(beta) = || y - X * beta ||^2
# 3) Normal Equations Analytical Solution:
#   beta = inv( X^T * X ) * X^T * y
#   Solved via NumPy: beta, residuals, rank, s = np.linalg.lstsq(X, y, rcond=None)
#   --> K_heat = beta[0]
#   --> K_cool = beta[1]

#* C) Model Prediction & Validation:
# 1) Model Prediction: T_est[i] = T_amb + (K_heat * W_f[i]) - (K_cool * N[i])
# 2) Error Residuals: e_T[i] = T[i] - T_est[i]
# 3) Fixed-Point Q16.16 Representation:
#   - K_heat_quantized = round( K_heat * (2^16) )
#   - K_cool_quantized = round( K_cool * (2^16) )
# 4) Physical Constraint Gates:
#   - K_heat > 0 (combustion must release thermal energy)
#   - K_cool > 0 (mass airflow must remove heat via convective cooling)


#* ==============================================================================================
#* 4. STATISTICAL EVALUATION & VERIFICATION METRICS (APPLIED PER SUBSYSTEM)
#* ==============================================================================================
# 1) Mean Absolute Error (MAE):     MAE = (1/M) * sum( abs(e[i]) )
# 2) Maximum Peak Error (ME):        ME = max( abs(e[i]) )
# 3) Mean Squared Error (MSE):       MSE = (1/M) * sum( e[i]^2 )
# 4) Root Mean Square Error (RMSE): RMSE = sqrt( MSE )
# 5) Coefficient of Determination (R^2):
#   R^2 = 1.0 - ( sum( e[i]^2 ) / sum( (y_true[i] - mean(y_true))^2 ) )
# 6) Signal-to-Quantization-Noise Ratio (SQNR):
#   SQNR = 10 * log10( sum( y_true[i]^2 ) / sum( e[i]^2 ) )  [dB]

#* scripts/python/calibrate_gains.py

#* ======= Libraries =======
# ------- Natives. -------
from dataclasses import dataclass
from functools import partial
from pathlib import Path

# ------- Externals. -------
import numpy as np
import pandas as pd

from numpy import float64, int64
from numpy.typing import NDArray
from pandas import DataFrame

# ------- Custom. -------
from scripts.evaluation.calculate_metrics import CalculatedMetrics, MetricsCalculator
from scripts.utils.quantize import quantize_float

#* ======= Calibrateds Output Dataclass =======
@dataclass(frozen = True, slots = True)
class Calibrated:
    # -> Estimated Continuous (Floats) Gains.
    speed_gain_coeff: float
    compressor_pressure_gain: float
    combustion_heat_gain: float
    mass_overflow_cooling_gain: float
    combustion_base_temperature: float
    cooling_ratio: float

    # -> Quantized (Integers) Gains.
    speed_gain_coeff_quantized: int
    compressor_pressure_gain_quantized: int
    combustion_heat_gain_quantized: int
    mass_overflow_cooling_gain_quantized: int
    combustion_base_temperature_quantized: int

    # -> Subsystem Statistical Metrics.
    speed_metrics: CalculatedMetrics
    pressure_metrics: CalculatedMetrics
    temperature_metrics: CalculatedMetrics

#* ======= Config Gains Calibrator Dataclass =======
@dataclass(frozen = True, slots = True)
class CfgCalibrator:
    # -> Paths.
    sr30_benchmark_file_path: Path
    cooling_ratio_calibration_results_file_path: Path

    # -> Representation.
    fractional_bit_width: int
    int_bit_width: int

#* ======= Gains Calibrator Class =======
class Calibrator:
    def __init__(
            self,
            cfg_calibrator: CfgCalibrator
    ) -> None:
        self._cfg: CfgCalibrator = cfg_calibrator

    def _load_and_scale_benchmark(self) -> tuple[
            NDArray[float64],
            NDArray[float64],
            NDArray[float64],
            NDArray[float64]
        ]:
        """
        Loads the empirical SR-30 steady-state benchmark dataset and unscales raw LSBs.

        Parses the reference CSV file containing quantized fixed-point integer columns,
        converting fuel flow, spool speed, compressor pressure, and exhaust gas temperature
        into continuous physical floating-point engineering units.

        Returns:
            tuple[NDArray[float64], NDArray[float64], NDArray[float64], NDArray[float64]]:
                4-element tuple of continuous 1D NumPy arrays containing unscaled benchmark
                fuel flows [kg/h], rotational speeds [%], compressor pressures [kPa],
                and exhaust gas temperatures [°C].
        """
        # Loads csv file as a DataFrame.
        df: DataFrame = pd.read_csv(self._cfg.sr30_benchmark_file_path)

        # Converts external tabular format to arrays.
        fuel_flow_history: NDArray[int64] = df["fuel_flow"].to_numpy(dtype=int64)
        speed_history: NDArray[int64] = df["speed"].to_numpy(dtype=int64)
        pressure_history: NDArray[int64] = df["pressure"].to_numpy(dtype=int64)
        temperature_history: NDArray[int64] = df["temperature"].to_numpy(dtype=int64)

        # Unscales the integer values back to floating type.
        fuel_flow_history_unscaled: NDArray[float64] = fuel_flow_history / 2**(self._cfg.fractional_bit_width)
        speed_history_unscaled: NDArray[float64] = speed_history / 2**(self._cfg.fractional_bit_width)
        pressure_history_unscaled: NDArray[float64] = pressure_history / 2**(self._cfg.fractional_bit_width)
        temperature_history_unscaled: NDArray[float64] = temperature_history / 2**(self._cfg.fractional_bit_width)

        return (
            fuel_flow_history_unscaled,
            speed_history_unscaled,
            pressure_history_unscaled,
            temperature_history_unscaled
        )

    def _fit_speed_gain(
            self,
            fuel_flow_true: NDArray[float64],
            speed_true: NDArray[float64]
    ) -> tuple[float, CalculatedMetrics]:
        """
        Fits the rotor mechanical speed gain (K_N) via 1D OLS regression through the origin.

        Evaluates the steady-state equilibrium condition (dN/dt = 0):
        N = K_N * W_f
        K_N = sum(W_f[i] * N[i]) / sum(W_f[i]^2)

        Args:
            fuel_flow_true (NDArray[float64]): Commanded benchmark fuel flow rate [kg/h].
            speed_true (NDArray[float64]): Measured benchmark rotational spool speed [%].

        Raises:
            ValueError: If the identified speed gain is non-positive (K_N <= 0.0).

        Returns:
            tuple[float, CalculatedMetrics]: A 2-element tuple containing the identified
                continuous speed gain coefficient (K_N) and its statistical residual metrics.
        """
        # Computes the numerator and denominator with dot-products.
        numerator: float64 = np.dot(
            a = fuel_flow_true,
            b = speed_true
        )
        denominator: float64 = np.dot(
            a = fuel_flow_true,
            b = fuel_flow_true
        )

        # Calculates speed gain coefficient (K_N).
        speed_gain_coeff = float(numerator / denominator)

        # Checks for physical sanity (K_N > 0).
        if (speed_gain_coeff <= 0.0):
            raise ValueError(
                f"Speed gain K_N must be positive, got {speed_gain_coeff}"
            )

        # -> Quality Evaluation.
        # Computes the predicted array.
        speed_pred: NDArray[float64] = speed_gain_coeff * fuel_flow_true

        # Computes quality metrics.
        calculated_metrics: CalculatedMetrics = MetricsCalculator.calculate_metrics(
            arr_true = speed_true,
            arr_pred = speed_pred
        )

        return (
            speed_gain_coeff,
            calculated_metrics
        )

    def _fit_pressure_gain(
            self,
            speed_true: NDArray[float64],
            pressure_true: NDArray[float64],
            ambient_pressure: float,
    ) -> tuple[float, CalculatedMetrics]:
        """
        Fits the compressor pressure rise gain (K_P) via 1D OLS regression through the origin.

        Evaluates the steady-state turbomachinery pressure relationship (dP/dt = 0):
        (P - P_amb) = K_P * (N^2)
        K_P = sum((N[i]^2) * (P[i] - P_amb)) / sum((N[i]^2)^2)

        Args:
            speed_true (NDArray[float64]): Measured benchmark rotational spool speed [%].
            pressure_true (NDArray[float64]): Measured benchmark compressor outlet pressure [kPa].
            ambient_pressure (float): Atmospheric baseline ambient air pressure [kPa].

        Raises:
            ValueError: If the identified compressor pressure gain is non-positive (K_P <= 0.0).

        Returns:
            tuple[float, CalculatedMetrics]: A 2-element tuple containing the identified
                continuous pressure gain coefficient (K_P) and its statistical residual metrics.
        """
        # Computes the numerator and denominator with dot-products.
        input_regressor: NDArray[float64] = speed_true**2
        dependent: NDArray[float64] = pressure_true - ambient_pressure

        numerator: float64 = np.dot(
            a = input_regressor,
            b = dependent
        )
        denominator: float64 = np.dot(
            a = input_regressor,
            b = input_regressor
        )

        # Calculates the compressor pressure gain (K_P).
        pressure_gain = float(numerator / denominator)

        # Checks for physical sanity (K_P > 0).
        if (pressure_gain <= 0.0):
            raise ValueError(
                f"Compressor pressure gain K_P must be positive, got {pressure_gain}"
            )

        # -> Quality Evaluation.
        # Computes predicted array.
        pressure_pred: NDArray[float64] = ambient_pressure + (pressure_gain * input_regressor)

        # Computes quality metrics.
        calculated_metrics: CalculatedMetrics = MetricsCalculator.calculate_metrics(
            arr_true = pressure_true,
            arr_pred = pressure_pred
        )

        return (
            pressure_gain,
            calculated_metrics
        )

    def _fit_temperature_gains(
            self,
            fuel_flow_true: NDArray[float64],
            cooling_ratio: float,
            speed_true: NDArray[float64],
            temperature_true: NDArray[float64],
            ambient_temperature: float
    ) -> tuple[
            float,
            float,
            float,
            CalculatedMetrics
        ]:
        """
        Fits combustion heat and cooling gains with an active flameholding base offset.

        Resolves steady-state collinearity between fuel flow and rotor speed using the configured
        aerodynamic cooling ratio r = K_cool / K_heat:
        (T - T_amb) = T_comb_base + K_heat * (W_f - r * N)

        Computes K_heat and T_comb_base via 1D OLS linear regression with intercept, followed
        by back-calculating K_cool = K_heat * r.

        Args:
            fuel_flow_true (NDArray[float64]): Commanded benchmark fuel flow rate [kg/h].
            cooling_ratio (float): Cooling ratio between the heat and cooling gain. [%].
            speed_true (NDArray[float64]): Measured benchmark rotational spool speed [%].
            temperature_true (NDArray[float64]): Measured benchmark exhaust gas temperature [°C].
            ambient_temperature (float): Ambient baseline air temperature [°C].

        Raises:
            ValueError: If combustion heat gain (K_heat) or airflow cooling gain (K_cool) is non-positive.

        Returns:
            tuple[float, float, float, CalculatedMetrics]: A 4-element tuple containing:
                - heat_gain (float): Combustion heat gain (K_heat) [°C / (kg/h)].
                - cooling_gain (float): Mass-airflow cooling gain (K_cool) [°C / %].
                - combustion_base_temperature (float): Active combustion flameholding offset [°C].
                - calculated_metrics (CalculatedMetrics): Statistical residual error metrics.
        """
        # Constructs the single 1D regressor (x) and dependent vector (y).
        regressor: NDArray[float64] = fuel_flow_true - (cooling_ratio * speed_true)
        dependent: NDArray[float64] = temperature_true - ambient_temperature

        # Calculates the means.
        regressor_mean: float64 = np.mean(regressor)
        dependent_mean: float64 = np.mean(dependent)

        # Computes numerator and denominator.
        numerator: float64 = np.dot(
            a = (regressor - regressor_mean),
            b = (dependent - dependent_mean)
        )
        denominator: float64 = np.dot(
            a = (regressor - regressor_mean),
            b = (regressor - regressor_mean)
        )

        # Calculates heat- (K_heat) and cooling (K_cool) gains.
        heat_gain = float(numerator / denominator)
        cooling_gain: float = heat_gain * cooling_ratio

        # Checks for physical sanity (K_heat > 0 and K_cool > 0).
        if (heat_gain <= 0.0):
            raise ValueError(
                f"Combustion heat gain K_heat must be positive, got {heat_gain}"
            )
        if (cooling_gain <= 0.0):
            raise ValueError(
                f"Mass overflow cooling gain K_cool must be positive, got {cooling_gain}"
            )

        # Calculates intercept (T_combustion_base).
        combustion_base_temperature = float(dependent_mean - (heat_gain * regressor_mean))

        # -> Quality Evaluation.
        # Computes predicted array.
        temperature_pred: NDArray[float64] = ambient_temperature + combustion_base_temperature + (heat_gain * fuel_flow_true) - (cooling_gain * speed_true)

        # Computes quality metrics.
        calculated_metrics: CalculatedMetrics = MetricsCalculator.calculate_metrics(
            arr_true = temperature_true,
            arr_pred = temperature_pred
        )

        return (
            heat_gain,
            cooling_gain,
            combustion_base_temperature,
            calculated_metrics
        )

    def _fit_cooling_ratio(
            self,
            fuel_flow_true: NDArray[float64],
            speed_true: NDArray[float64],
            temperature_true: NDArray[float64],
            ambient_temperature: float
    ) -> float:
        # Calculates the physical search window.
        lower_bound: float = 0.10
        upper_bound: float = 0.90
        step_size: float = 1e-2

        discretized_lower_bound = round(lower_bound / step_size)
        discretized_upper_bound = round(upper_bound / step_size)

        # Sweeps the potential cooling ratio values.
        r2_history: NDArray[float64] = np.empty(
            (discretized_upper_bound - discretized_lower_bound) + 1,
            float64
        )
        cooling_ratio_history: NDArray[float64] = np.empty(
            (discretized_upper_bound - discretized_lower_bound) + 1,
            float64
        )

        for i, cooling_ratio in enumerate(range(discretized_lower_bound, (discretized_upper_bound + 1))):
            candidate_cooling_ratio: float = cooling_ratio * step_size

            # Calculates the temperature gains.
            (   _, # (heat_gain).
                _, # (cooling_gain).
                _, # (combustion_base_temperature).
                calculated_metrics
            ) = self._fit_temperature_gains(
                fuel_flow_true = fuel_flow_true,
                cooling_ratio = candidate_cooling_ratio,
                speed_true = speed_true,
                temperature_true = temperature_true,
                ambient_temperature = ambient_temperature
            )

            r2_history[i] = calculated_metrics.r2
            cooling_ratio_history[i] = candidate_cooling_ratio

        # Saves the R2 and cooling ratio histories as csv.
        self._cfg.cooling_ratio_calibration_results_file_path.parent.mkdir(
            parents = True,
            exist_ok = True
        )

        df = DataFrame(
            data = {
                "r2": r2_history,
                "cooling_ratio": cooling_ratio_history
            }
        )
        df.to_csv(
            self._cfg.cooling_ratio_calibration_results_file_path,
            index = False
        )

        # Finds the best cooling ratio.
        best_cooling_ratio_idx = int(np.argmax(r2_history))
        best_cooling_ratio = float(cooling_ratio_history[best_cooling_ratio_idx])

        return best_cooling_ratio

    def run_calibration(
            self,
            ambient_conditions: tuple[float, float]
    ) -> Calibrated:
        # Unpacks the conditions.
        (   ambient_pressure,
            ambient_temperature
        ) = ambient_conditions

        # Loads and scales the benchmark.
        (   fuel_flow_true,
            speed_true,
            pressure_true,
            temperature_true
        ) = self._load_and_scale_benchmark()

        # Calls the calibrators.
        (   speed_gain,
            speed_metrics
        ) = self._fit_speed_gain(
            fuel_flow_true = fuel_flow_true,
            speed_true = speed_true
        )
        (   pressure_gain,
            pressure_metrics
        ) = self._fit_pressure_gain(
            speed_true = speed_true,
            pressure_true = pressure_true,
            ambient_pressure = ambient_pressure
        )
        cooling_ratio = self._fit_cooling_ratio(
            fuel_flow_true = fuel_flow_true,
            speed_true = speed_true,
            temperature_true = temperature_true,
            ambient_temperature = ambient_temperature
        )
        (   heat_gain,
            cooling_gain,
            combustion_base_temperature,
            temperature_metrics
        ) = self._fit_temperature_gains(
            fuel_flow_true = fuel_flow_true,
            cooling_ratio = cooling_ratio,
            speed_true = speed_true,
            temperature_true = temperature_true,
            ambient_temperature = ambient_temperature
        )

        # -> Continous Gains Quantization.
        # Pre-binds the common keyword arguments.
        quantize_float_partial = partial(
            quantize_float,
            int_bit_width = self._cfg.int_bit_width,
            fractional_bit_width = self._cfg.fractional_bit_width,
            signed = False
        )

        speed_gain_quantized: int = quantize_float_partial(speed_gain)
        pressure_gain_quantized: int = quantize_float_partial(pressure_gain)
        heat_gain_quantized: int = quantize_float_partial(heat_gain)
        cooling_gain_quantized: int = quantize_float_partial(cooling_gain)
        combustion_base_temperature_quantized: int = quantize_float_partial(combustion_base_temperature)

        # Packs everything into output dataclass.
        return Calibrated(
            speed_gain_coeff = speed_gain,
            compressor_pressure_gain = pressure_gain,
            combustion_heat_gain = heat_gain,
            mass_overflow_cooling_gain = cooling_gain,
            combustion_base_temperature = combustion_base_temperature,
            cooling_ratio = cooling_ratio,
            speed_gain_coeff_quantized = speed_gain_quantized,
            compressor_pressure_gain_quantized = pressure_gain_quantized,
            combustion_heat_gain_quantized = heat_gain_quantized,
            mass_overflow_cooling_gain_quantized = cooling_gain_quantized,
            combustion_base_temperature_quantized = combustion_base_temperature_quantized,
            speed_metrics = speed_metrics,
            pressure_metrics = pressure_metrics,
            temperature_metrics = temperature_metrics
        )

    @classmethod
    def print_calibration_report(
            cls,
            calibrated_gains: Calibrated
    ) -> None:
        """
        Prints a formatted tabular terminal report of the empirical calibration results.

        Displays identified continuous parameters, quantized Q16.16 integer LSB values,
        coefficient of determination (R²) scores, the swept cooling ratio (r), and
        detailed residual error metrics (MAE, RMSE, Peak Error) for verification.

        Args:
            calibrated_gains (Calibrated): Dataclass containing identified gains, cooling ratio, and metrics.

        Returns:
            None
        """
        divider_double: str = "=" * 94
        divider_single: str = "-" * 94

        print()
        print(divider_double)
        print("          EMPIRICAL SYSTEM IDENTIFICATION & CALIBRATION REPORT (SR-30 BENCHMARK)          ")
        print(divider_double)
        print(
            f"  {'Subsystem / Gain Parameter':<28} | "
            f"{'Symbol':^8} | "
            f"{'Continuous':^14} | "
            f"{'Quantized (Q16.16)':^18} | "
            f"{'Fit (R²)':^10}"
        )
        print(divider_single)
        print(
            f"  {'Rotational Speed Gain':<28} | "
            f"{'K_N':^8} | "
            f"{calibrated_gains.speed_gain_coeff:>14.4f} | "
            f"{f'{calibrated_gains.speed_gain_coeff_quantized:,} LSBs':>18} | "
            f"{calibrated_gains.speed_metrics.r2:>10.4f}"
        )
        print(
            f"  {'Compressor Pressure Gain':<28} | "
            f"{'K_P':^8} | "
            f"{calibrated_gains.compressor_pressure_gain:>14.4f} | "
            f"{f'{calibrated_gains.compressor_pressure_gain_quantized:,} LSBs':>18} | "
            f"{calibrated_gains.pressure_metrics.r2:>10.4f}"
        )
        print(
            f"  {'Combustion Heat Gain':<28} | "
            f"{'K_heat':^8} | "
            f"{calibrated_gains.combustion_heat_gain:>14.4f} | "
            f"{f'{calibrated_gains.combustion_heat_gain_quantized:,} LSBs':>18} | "
            f"{calibrated_gains.temperature_metrics.r2:>10.4f}"
        )
        print(
            f"  {'Mass-Airflow Cooling Gain':<28} | "
            f"{'K_cool':^8} | "
            f"{calibrated_gains.mass_overflow_cooling_gain:>14.4f} | "
            f"{f'{calibrated_gains.mass_overflow_cooling_gain_quantized:,} LSBs':>18} | "
            f"{calibrated_gains.temperature_metrics.r2:>10.4f}"
        )
        print(
            f"  {'Combustion Base Temp.':<28} | "
            f"{'T_comb':^8} | "
            f"{calibrated_gains.combustion_base_temperature:>14.4f} | "
            f"{f'{calibrated_gains.combustion_base_temperature_quantized:,} LSBs':>18} | "
            f"{calibrated_gains.temperature_metrics.r2:>10.4f}"
        )
        print(
            f"  {'Cooling Ratio (Swept)':<28} | "
            f"{'r':^8} | "
            f"{calibrated_gains.cooling_ratio:>14.4f} | "
            f"{'-':^18} | "
            f"{calibrated_gains.temperature_metrics.r2:>10.4f}"
        )
        print(divider_single)
        print("  DETAILED SUBSYSTEM RESIDUAL ERROR METRICS:")
        print(
            f"  • Rotational Speed (N):   MAE = {calibrated_gains.speed_metrics.mae:>7.4f} %  | "
            f"RMSE = {calibrated_gains.speed_metrics.rmse:>7.4f} %  | "
            f"Peak Error = {calibrated_gains.speed_metrics.abs_max:>7.4f} %"
        )
        print(
            f"  • Compressor Pressure (P):MAE = {calibrated_gains.pressure_metrics.mae:>7.4f} kPa| "
            f"RMSE = {calibrated_gains.pressure_metrics.rmse:>7.4f} kPa| "
            f"Peak Error = {calibrated_gains.pressure_metrics.abs_max:>7.4f} kPa"
        )
        print(
            f"  • Exhaust Gas Temp. (EGT):MAE = {calibrated_gains.temperature_metrics.mae:>7.4f} °C | "
            f"RMSE = {calibrated_gains.temperature_metrics.rmse:>7.4f} °C | "
            f"Peak Error = {calibrated_gains.temperature_metrics.abs_max:>7.4f} °C"
        )
        print(divider_double)