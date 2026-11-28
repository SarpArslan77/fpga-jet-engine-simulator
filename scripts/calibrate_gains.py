#? ==============================================================================================
#? SYSTEM IDENTIFICATION & PARAMETER CALIBRATION (SR-30 BENCHMARK)
#? ==============================================================================================
#? In order to calibrate the mathematical transfer gains from experimental steady-state data,
#?   the continuous ODE equilibrium conditions (dx/dt = 0) are solved via Ordinary Least Squares (OLS)
#?   regression through the origin. Decoupled parameter estimation is performed on measured states
#?   to guarantee individual component physical validity and prevent artificial parameter masking.

#* ==============================================================================================
#* 1. ROTATIONAL SPOOL SPEED GAIN (K_N)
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
#   where as: P: Compressor Pressure [kPa], P_amb: Ambient Pressure [kPa], N: Spool Speed [%].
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
#             W_f: Fuel Flow [kg/h], N: Spool Speed [%].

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

#* scripts/calibrate_gains.py

#* ======= Libraries =======
# ------- Natives. -------
from dataclasses import dataclass
from pathlib import Path

# ------- Externals. -------
import numpy as np
import pandas as pd

from numpy import float64, int64
from numpy.typing import NDArray
from pandas import DataFrame

# ------- Custom. -------
from scripts.calculate_metrics import CalculatedMetrics, MetricsCalculator

#* ======= Calibrated Gains Output Dataclass =======
@dataclass(frozen = True, slots = True)
class CalibratedGains:
    # ------- Estimated Continuous (Floats) Gains. -------
    speed_gain_coeff: float
    compressor_pressure_gain: float
    combustion_heat_gain: float
    mass_overflow_cooling_gain: float

    # ------- Quantized (Integers) Gains. -------
    speed_gain_coeff_quantized: int
    compressor_pressure_gain_quantized: int
    combustion_heat_gain_quantized: int
    mass_overflow_cooling_gain_quantized: int

    # ------- Subsystem Statistical Metrics. -------
    speed_metrics: CalculatedMetrics
    pressure_metrics: CalculatedMetrics
    temperature_metrics: CalculatedMetrics

#* ======= Config Gains Calibrator Dataclass =======
@dataclass(frozen = True, slots = True)
class ConfigGainsCalibrator:
    sr30_benchmark_file_path: Path

    fractional_bit_width: int

#* ======= Gains Calibrator Class =======
class GainsCalibrator:
    def __init__(
            self,
            config_gains_calibrator: ConfigGainsCalibrator
    ) -> None:
        self._cfg: ConfigGainsCalibrator = config_gains_calibrator

    def _load_and_scale_benchmark(self) -> tuple[NDArray[float64], NDArray[float64], NDArray[float64], NDArray[float64]]:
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
            raise ValueError(f"Speed gain K_N must be positive, got {speed_gain_coeff}")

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
            raise ValueError(f"Compressor pressure gain K_P must be positive, got {pressure_gain}")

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
            speed_true: NDArray[float64],
            temperature_true: NDArray[float64],
            ambient_temperature: float
    ) -> tuple[float, float, CalculatedMetrics]:
        # Calculates the dependent vector (y).
        dependent: NDArray[float64] = temperature_true - ambient_temperature

        # Builds the 2D design matrix (X).
        #TODO AC
        design_matrix: NDArray[float64] = np.column_stack(tup = (fuel_flow_true, -speed_true))

        # Solves via Least Squares.
        #TODO AC
        least_squares_solution_matrix: NDArray[float64] = np.linalg.lstsq(
            a = dependent,
            b = design_matrix,
            rcond = None
        )

        heat_gain = float(least_squares_solution_matrix[0]) # (K_heat).
        cooling_gain = float(least_squares_solution_matrix[1]) # (K_cool).

        # Checks for physical sanity (K_heat > 0 and K_cool > 0).
        if (heat_gain <= 0.0):
            raise ValueError(f"Combustion heat gain K_heat must be positive, got {heat_gain}")
        if (cooling_gain <= 0.0):
            raise ValueError(f"Mass overflow cooling gain K_cool must be positive, got {cooling_gain}")

        # -> Quality Evaluation.
        # Computes predicted array.
        temperature_pred: NDArray[float64] = ambient_temperature + (heat_gain * fuel_flow_true) - (cooling_gain * speed_true)

        # Computes quality metrics.
        calculated_metrics: CalculatedMetrics = MetricsCalculator.calculate_metrics(
            arr_true = temperature_true,
            arr_pred = temperature_pred
        )

        return (
            heat_gain,
            cooling_gain,
            calculated_metrics
        )

    #! def run_calibration