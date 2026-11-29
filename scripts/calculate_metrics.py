
#* scripts/calculate_metrics.py

#* ======= Libraries =======
# ------- Native. -------
from dataclasses import dataclass

# ------- Externals. -------
import numpy as np

from numpy import float64, inf
from numpy.typing import NDArray

#* ======= Calculated Metrics Output Dataclass =======
@dataclass(frozen = True, slots = True)
class CalculatedMetrics:
    #TODO AD
    mae: float
    abs_max: float
    mse: float
    rmse: float
    sqnr: float
    r2: float

#* ======= Metric Calculator =======
class MetricsCalculator:
    #TODO AD
    @staticmethod
    def _calculate_mae(arr: NDArray[float64]) -> float:
        #TODO AD
        return float(np.mean(np.abs(arr)))

    @staticmethod
    def _find_abs_max(arr: NDArray[float64]) -> float:
        #TODO AD
        return float(np.max(np.abs(arr)))

    @staticmethod
    def _calculate_mse_and_rmse(arr: NDArray[float64]) -> tuple[float, float]:
        #TODO AD
        # Calculates the MSE and then roots it for RMSE.
        mse = float(np.mean(arr**2))

        rmse = float(np.sqrt(mse))

        return (mse, rmse)

    @staticmethod
    def _calculate_sqnr(
            arr_true: NDArray[float64],
            error_arr: NDArray[float64]
    ) -> float:
        #TODO AD
        # ------- Calculates SQNR. -------
        # Calculates the signals powers.
        original_signal_power: NDArray[float64] = arr_true ** 2
        error_power: NDArray[float64] = error_arr ** 2

        # Sums the power of each element.
        original_signal_power_summed: float = np.sum(a = original_signal_power)
        error_power_summed: float = np.sum(a = error_power)

        # Handles the edge cases for the return values.
        if (original_signal_power_summed == 0.0):
            return (-inf)
        elif (error_power_summed == 0.0):
            return inf
        else:
            return float(10 * np.log10(original_signal_power_summed / error_power_summed)) # [dB].

    @staticmethod
    def _calculate_r2(
            arr_true: NDArray[float64],
            arr_pred: NDArray[float64]
    ) -> float:
        #TODO AD
        # Calculates the R2 score.
        numerator: float64 = np.sum(a = (arr_true - arr_pred)**2)
        arr_true_mean: float64 = np.mean(arr_true)
        denominator: float64 = np.sum(a = (arr_true - arr_true_mean)**2)

        return float(1.0 - (numerator / denominator))

    @classmethod
    def calculate_metrics(
            cls,
            arr_true: NDArray[float64],
            arr_pred: NDArray[float64]
    ) -> CalculatedMetrics:
        # Calculates the error residual array.
        error_arr: NDArray[float64] = arr_true - arr_pred

        # Calculates the metrics.
        mae: float = cls._calculate_mae(arr = error_arr)
        abs_max: float = cls._find_abs_max(arr = error_arr)
        (   mse,
            rmse
        ) = cls._calculate_mse_and_rmse(arr = error_arr)

        sqnr: float = cls._calculate_sqnr(
            arr_true = arr_true,
            error_arr = error_arr
        )

        r2: float = cls._calculate_r2(
            arr_true = arr_true,
            arr_pred = arr_pred
        )

        # Returns the output dataclass.
        return CalculatedMetrics(
            mae = mae,
            abs_max = abs_max,
            mse = mse,
            rmse = rmse,
            sqnr = sqnr,
            r2 = r2
        )

    @classmethod
    def print_metrics(
            cls,
            state_name: str,
            calculated_metrics: CalculatedMetrics
    ) -> None:
        #TODO AD
        # Prints the calculated netrics.
        print(
            f"  [STATE] {state_name:<24} | "
            f"MAE: {calculated_metrics.mae:>8.4f} | "
            f"ME: {calculated_metrics.abs_max:>8.4f} | "
            f"RMSE: {calculated_metrics.rmse:>8.4f} | "
            f"R²: {calculated_metrics.r2:>7.4f} | "
            f"SQNR: {calculated_metrics.sqnr:>7.2f} dB"
        )