
#* scripts/python/calculate_metrics.py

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
    """
    Immutable container holding statistical residual and signal quality metrics.

    Stores statistical verification results evaluated across continuous reference
    and quantized fixed-point time series, including absolute error bounds, root
    mean square deviations, and signal-to-quantization-noise ratios.

    Attributes:
        mae (float): Mean Absolute Error between reference and test arrays.
        abs_max (float): Maximum peak absolute error (worst-case deviation).
        mse (float): Mean Squared Error between reference and test arrays.
        rmse (float): Root Mean Square Error in physical engineering units.
        sqnr (float): Signal-to-Quantization-Noise Ratio expressed in decibels [dB].
        r2 (float): Coefficient of determination measuring statistical goodness-of-fit.
    """
    mae: float
    abs_max: float
    mse: float
    rmse: float
    sqnr: float
    r2: float

#* ======= Metric Calculator =======
class MetricsCalculator:
    """
    Stateless statistical evaluation engine and numerical verification analyzer.

    Computes numerical fidelity metrics, residual error distributions, and
    quantization noise degradation across continuous 64-bit floating-point and
    bit-true Q16.16 fixed-point simulation histories to validate DO-254
    algorithmic equivalence.
    """
    @staticmethod
    def _calculate_mae(arr: NDArray[float64]) -> float:
        """
        Computes the Mean Absolute Error (MAE) across a residual error array.

        Evaluates the arithmetic mean of absolute error residuals:
        MAE = (1 / M) * sum(|e[i]|)

        Args:
            arr (NDArray[float64]): 1D array of signed error residuals (y_true - y_pred).

        Returns:
            float: Evaluated Mean Absolute Error scalar.
        """
        return float(np.mean(np.abs(arr)))

    @staticmethod
    def _find_abs_max(arr: NDArray[float64]) -> float:
        """
        Identifies the worst-case maximum peak absolute error across an error array.

        Determines the maximum absolute deviation:
        ME = max(|e[i]|)

        Args:
            arr (NDArray[float64]): 1D array of signed error residuals (y_true - y_pred).

        Returns:
            float: Absolute magnitude of the maximum peak error observed.
        """
        return float(np.max(np.abs(arr)))

    @staticmethod
    def _calculate_mse_and_rmse(arr: NDArray[float64]) -> tuple[float, float]:
        """
        Computes the Mean Squared Error (MSE) and Root Mean Square Error (RMSE).

        Evaluates second-order residual statistics:
        MSE = (1 / M) * sum(e[i]^2)
        RMSE = sqrt(MSE)

        Args:
            arr (NDArray[float64]): 1D array of signed error residuals (y_true - y_pred).

        Returns:
            tuple[float, float]: A 2-element tuple containing:
                - mse (float): Mean Squared Error.
                - rmse (float): Root Mean Square Error in physical engineering units.
        """
        # Calculates the MSE and then roots it for RMSE.
        mse = float(np.mean(arr**2))

        rmse = float(np.sqrt(mse))

        return (mse, rmse)

    @staticmethod
    def _calculate_sqnr(
            arr_true: NDArray[float64],
            error_arr: NDArray[float64]
    ) -> float:
        """
        Calculates the Signal-to-Quantization-Noise Ratio (SQNR) in decibels [dB].

        Computes the ratio of true reference signal power to quantization noise power:
        SQNR = 10 * log10( sum(y_true[i]^2) / sum(e[i]^2) )

        Handles boundary conditions where signal power or error power evaluates to zero,
        returning -inf or +inf accordingly.

        Args:
            arr_true (NDArray[float64]): Reference baseline signal array.
            error_arr (NDArray[float64]): Difference residual array (arr_true - arr_pred).

        Returns:
            float: Signal-to-Quantization-Noise Ratio expressed in decibels [dB].
        """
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
        """
        Evaluates the coefficient of determination (R² score) for regression fit.

        Quantifies the proportion of variance explained by the model prediction:
        R² = 1.0 - ( sum((y_true[i] - y_pred[i])^2) / sum((y_true[i] - mean(y_true))^2) )

        Args:
            arr_true (NDArray[float64]): Ground-truth or reference baseline array.
            arr_pred (NDArray[float64]): Predicted or evaluated fixed-point signal array.

        Returns:
            float: Coefficient of determination (R²) score.
        """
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
        """
        Executes a complete statistical evaluation suite comparing reference and predicted arrays.

        Computes difference residuals and aggregates MAE, maximum peak error, MSE, RMSE,
        Signal-to-Quantization-Noise Ratio (SQNR), and coefficient of determination (R²)
        into an immutable CalculatedMetrics dataclass.

        Args:
            arr_true (NDArray[float64]): Ground-truth reference signal array.
            arr_pred (NDArray[float64]): Test or quantized fixed-point signal array.

        Returns:
            CalculatedMetrics: Immutable container holding all calculated residual
                and quality metrics.
        """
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
        """
        Prints a standardized, single-line terminal summary of calculated state metrics.

        Formats MAE, Peak Error (ME), RMSE, R², and SQNR metrics into aligned tabular columns
        for real-time pipeline monitoring and regression inspection.

        Args:
            state_name (str): Canonical state variable name (e.g., 'Rotational Speed').
            calculated_metrics (CalculatedMetrics): Container holding evaluated statistical metrics.

        Returns:
            None
        """
        # Prints the calculated netrics.
        print(
            f"  [STATE] {state_name:<24} | "
            f"MAE: {calculated_metrics.mae:>8.4f} | "
            f"ME: {calculated_metrics.abs_max:>8.4f} | "
            f"RMSE: {calculated_metrics.rmse:>8.4f} | "
            f"R²: {calculated_metrics.r2:>7.4f} | "
            f"SQNR: {calculated_metrics.sqnr:>7.2f} dB"
        )