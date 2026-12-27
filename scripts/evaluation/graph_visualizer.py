#* sim_model/graph_visualizer.py

#* ======= Libraries =======
# ------- Native. -------
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

# ------- Externals. -------
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from matplotlib.axes import Axes
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from numpy import float64, int64
from numpy.typing import NDArray
from pandas import DataFrame

# Defines custom types.
LegendLocType = Literal[
    "best",
    "upper right",
    "upper left",
    "lower left",
    "lower right",
    "right",
    "center left",
    "center right",
    "lower center",
    "upper center",
    "center"
]

#* ======= Graph Visualizer's Config Dataclass =======
@dataclass(frozen = True)
class CfgGraphVisualizer:
    """
    Configuration dataclass defining styling and threshold parameters for telemetry plots.

    Encapsulates Matplotlib rendering styles (colors, linestyles, linewidths, and alphas)
    for side-by-side floating-point and fixed-point telemetry comparison, as well as
    annotations for physical failure markers.

    Attributes:
        fuel_flow_floating_linestyle (str): Linestyle for floating-point fuel flow curve.
        fuel_flow_floating_color (str): Matplotlib color string for floating-point fuel flow.
        fuel_flow_floating_linewidth (float): Line width for floating-point fuel flow curve.
        fuel_flow_fixed_point_linestyle (str): Linestyle for fixed-point fuel flow curve.
        fuel_flow_fixed_point_color (str): Matplotlib color string for fixed-point fuel flow.
        fuel_flow_fixed_point_linewidth (float): Line width for fixed-point fuel flow curve.
        speed_floating_linestyle (str): Linestyle for floating-point rotational speed curve.
        speed_floating_color (str): Matplotlib color string for floating-point rotational speed.
        speed_floating_linewidth (float): Line width for floating-point rotational speed curve.
        speed_fixed_point_linestyle (str): Linestyle for fixed-point rotational speed curve.
        speed_fixed_point_color (str): Matplotlib color string for fixed-point rotational speed.
        speed_fixed_point_linewidth (float): Line width for fixed-point rotational speed curve.
        fuel_flow_and_speed_grid_linestyle (str): Linestyle for fuel flow and speed subplot grid.
        fuel_flow_and_speed_grid_alpha (float): Opacity alpha factor for fuel flow and speed grid.
        pressure_floating_linestyle (str): Linestyle for floating-point compressor pressure curve.
        pressure_floating_color (str): Matplotlib color string for floating-point compressor pressure.
        pressure_floating_linewidth (float): Line width for floating-point compressor pressure curve.
        pressure_fixed_point_linestyle (str): Linestyle for fixed-point compressor pressure curve.
        pressure_fixed_point_color (str): Matplotlib color string for fixed-point compressor pressure.
        pressure_fixed_point_linewidth (float): Line width for fixed-point compressor pressure curve.
        pressure_grid_linestyle (str): Linestyle for compressor pressure subplot grid.
        pressure_grid_alpha (float): Opacity alpha factor for compressor pressure grid.
        temperature_floating_linestyle (str): Linestyle for floating-point exhaust temperature curve.
        temperature_floating_color (str): Matplotlib color string for floating-point exhaust temperature.
        temperature_floating_linewidth (float): Line width for floating-point exhaust temperature curve.
        temperature_fixed_point_linestyle (str): Linestyle for fixed-point exhaust temperature curve.
        temperature_fixed_point_color (str): Matplotlib color string for fixed-point exhaust temperature.
        temperature_fixed_point_linewidth (float): Line width for fixed-point exhaust temperature curve.
        temperature_grid_linestyle (str): Linestyle for exhaust temperature subplot grid.
        temperature_grid_alpha (float): Opacity alpha factor for exhaust temperature grid.
        max_speed (float): Rotational speed threshold above which an engine overspeed failure occurs [%].
        engine_failure_line_color (str): Color of the vertical marker indicating engine failure.
        engine_failure_line_linestyle (str): Linestyle of the vertical engine failure marker.
        engine_failure_line_linewidth (float): Line width of the vertical engine failure marker.
        engine_failure_text_color (str): Color of the failure annotation label.
        engine_failure_text_fontsize (int): Font size for the failure annotation label.
        engine_failure_text_fontweight (str): Font weight for the failure annotation label.
        graph_dir_path (Path): Output directory path for saving generated publication figures.
    """
    # ------- Plot Attributes. -------
    # Fuel Flow and Speed (Floating).
    fuel_flow_floating_linestyle: str
    fuel_flow_floating_color: str
    fuel_flow_floating_linewidth: float

    # Fuel Flow (Fixed Point).
    fuel_flow_fixed_point_linestyle: str
    fuel_flow_fixed_point_color: str
    fuel_flow_fixed_point_linewidth: float

    # Speed (Floating).
    speed_floating_linestyle: str
    speed_floating_color: str
    speed_floating_linewidth: float

    # Speed (Fixed Point).
    speed_fixed_point_linestyle: str
    speed_fixed_point_color: str
    speed_fixed_point_linewidth: float

    # Fuel Flow & Speed Grid.
    fuel_flow_and_speed_grid_linestyle: str
    fuel_flow_and_speed_grid_alpha: float

    # Pressure (Floating).
    pressure_floating_linestyle: str
    pressure_floating_color: str
    pressure_floating_linewidth: float

    # Pressure (Fixed Point).
    pressure_fixed_point_linestyle: str
    pressure_fixed_point_color: str
    pressure_fixed_point_linewidth: float

    # Pressure Grid.
    pressure_grid_linestyle: str
    pressure_grid_alpha: float

    # Temperature (Floating).
    temperature_floating_linestyle: str
    temperature_floating_color: str
    temperature_floating_linewidth: float

    # Temperature (Fixed Point).
    temperature_fixed_point_linestyle: str
    temperature_fixed_point_color: str
    temperature_fixed_point_linewidth: float

    # Temperature Grid.
    temperature_grid_linestyle: str
    temperature_grid_alpha: float

    # ------- Marker Conditions. -------
    max_speed: float

    engine_failure_line_color: str
    engine_failure_line_linestyle: str
    engine_failure_line_linewidth: float

    engine_failure_text_color: str
    engine_failure_text_fontsize: int
    engine_failure_text_fontweight: str

    # ------- Path. -------
    graph_dir_path: Path

#* ======= Graph Visualizer =======
histories_type = tuple[NDArray[float64 | int64], NDArray[float64 | int64], NDArray[float64 | int64], NDArray[float64 | int64]]

class GraphVisualizer:
    """
    Interactive telemetry visualizer for engine simulation histories.

    Constructs dedicated Matplotlib subplots for engine operational states:
    1. Fuel Flow and Rotational Speed over time.
    2. Compressor Pressure over time.
    3. Exhaust Gas Temperature (EGT) over time.

    Integrates interactive checkbox widgets to selectively toggle continuous floating-point
    reference traces and quantized fixed-point responses independently, and detects and marks
    structural failure boundary events.
    """
    def __init__(
            self,
            cfg_graph_visualizer: CfgGraphVisualizer
    ) -> None:
        """
        Initializes the GraphVisualizer with rendering and styling parameters.

        Args:
            cfg_graph_visualizer (CfgGraphVisualizer): Configuration dataclass containing
                visual parameters, line properties, grid styles, and failure criteria.

        Returns:
            None
        """
        self._cfg: CfgGraphVisualizer = cfg_graph_visualizer

    def _apply_axes_styling(
            self,
            ax: Axes,
            ax_title: str,
            ax_xlabel: str,
            ax_ylabel: str,
            grid_linestyle: str,
            grid_alpha: float
    ) -> None:
        """
        Applies clean, modern IEEE publication-grade formatting to a Matplotlib axis.

        Configures typography weights, padding, spine border colors, tick parameters,
        and subtle background grid lines.

        Args:
            ax (Axes): Target Matplotlib axis object to style.
            ax_title (str): Subplot title string (empty string to omit).
            ax_xlabel (str): Horizontal axis label string (empty string to omit).
            ax_ylabel (str): Vertical axis label string (empty string to omit).
            grid_linestyle (str): Grid line style pattern.
            grid_alpha (float): Opacity factor for background grid lines.

        Returns:
            None
        """
        if ax_title:
            ax.set_title(ax_title, fontsize = 11, fontweight = "bold", pad = 10, color = "#0F172A")
        if ax_xlabel:
            ax.set_xlabel(ax_xlabel, fontsize = 10, fontweight = "normal", labelpad = 6, color = "#1E293B")
        if ax_ylabel:
            ax.set_ylabel(ax_ylabel, fontsize = 10, fontweight = "normal", labelpad = 6, color = "#1E293B")

        # Configures clean, subtle border spines.
        for spine in ax.spines.values():
            spine.set_color("#CBD5E1")
            spine.set_linewidth(1.0)

        # Configures crisp, non-intrusive tick marks.
        ax.tick_params(colors = "#334155", labelsize = 9, width = 0.8)

        # Applies soft background grid lines.
        if grid_linestyle and grid_alpha:
            ax.grid(True, linestyle = grid_linestyle, alpha = grid_alpha, color = "#E2E8F0", linewidth = 0.8)

    def _plot_data_history(
            self,
            ax: Axes,

            time_history: NDArray[float64],
            data_history: NDArray[float64 | int64],

            data_label: str,
            data_linestyle: str,
            data_color: str,
            data_linewidth: float,

            ax_title: str,
            ax_xlabel: str,
            ax_ylabel: str,

            grid_linestyle: str,
            grid_alpha: float,

            legend_loc: LegendLocType,
            ncol: int = 1
    ) -> Line2D:
        """
        Plots a state trajectory array onto a specified Matplotlib axis with publication styling.

        Configures antialiased line rendering, axis aesthetics via helper methods, and
        professional framed legends.

        Args:
            ax (Axes): Target Matplotlib axis object to plot onto.
            time_history (NDArray[float64]): Array of simulation time points [s].
            data_history (NDArray[float64 | int64]): Logged physical or scaled state telemetry values.
            data_label (str): Label string for legend display.
            data_linestyle (str): Line style pattern (e.g., '-', '--', ':').
            data_color (str): Matplotlib color identifier string.
            data_linewidth (float): Line stroke width.
            ax_title (str): Subplot title string (empty string to omit).
            ax_xlabel (str): Horizontal axis label string (empty string to omit).
            ax_ylabel (str): Vertical axis label string (empty string to omit).
            grid_linestyle (str): Grid line style pattern (empty string to omit grid).
            grid_alpha (float): Opacity factor for the background grid lines.
            legend_loc (LegendLocType): Legend positioning string (e.g., 'upper right', 'lower right').

        Returns:
            Line2D: The constructed 2D line plot object.
        """
        # Plots the data on the provided axes with antialiasing enabled.
        line, = ax.plot(
            time_history,
            data_history,
            label = data_label,
            linestyle = data_linestyle,
            color = data_color,
            linewidth = data_linewidth,
            antialiased = True
        )

        # Applies modern axis formatting and grid styling.
        self._apply_axes_styling(
            ax = ax,
            ax_title = ax_title,
            ax_xlabel = ax_xlabel,
            ax_ylabel = ax_ylabel,
            grid_linestyle = grid_linestyle,
            grid_alpha = grid_alpha
        )

        # Configures an elegant, semi-transparent legend frame.
        ax.legend(
            loc = legend_loc,
            frameon = True,
            facecolor = "white",
            edgecolor = "#E2E8F0",
            framealpha = 0.95,
            fontsize = 8.5,
            ncol = ncol
        )

        return line

    def _add_failure_marker(
            self,
            failure_indices: NDArray[int64],
            time_history: NDArray[float64],
            axes: list[Axes]
    ) -> None:
        """
        Draws authoritative vertical failure marker lines and text annotations across all telemetry axes.

        Locates the exact simulation timestamp where engine safety limits were first breached
        and renders a dashed threshold line with a styled callout box across the subplots.

        Args:
            failure_indices (NDArray[int64]): Indices of simulation steps where engine speed exceeded max_speed.
            time_history (NDArray[float64]): Array of physical simulation timestamps in seconds.
            axes (list[Axes]): List of active Matplotlib subplot axes to annotate.

        Returns:
            None
        """
        first_failure_idx = int(failure_indices[0])
        failure_time = float(time_history[first_failure_idx])

        # Draws a vertical line and a highlighted callout box across all subplots.
        for ax in axes:
            ax.axvline(
                x = failure_time,
                color = self._cfg.engine_failure_line_color,
                linestyle = self._cfg.engine_failure_line_linestyle,
                linewidth = self._cfg.engine_failure_line_linewidth,
                alpha = 0.9
            )

            _, ax_y_top_limit = ax.get_ylim()
            engine_failure_text_y_pos = ax_y_top_limit * 0.92

            ax.text(
                x = failure_time + 0.3,
                y = engine_failure_text_y_pos,
                s = "Emergency Cutoff Trip",
                color = self._cfg.engine_failure_text_color,
                fontsize = self._cfg.engine_failure_text_fontsize,
                fontweight = self._cfg.engine_failure_text_fontweight,
                bbox = dict(boxstyle = "round,pad=0.2", facecolor = "#FEE2E2", edgecolor = "#EF4444", alpha = 0.8),
                horizontalalignment = "left"
            )

    def run_engine_visualization(
            self,
            histories_floating: histories_type,
            histories_fixed_point_scaled: histories_type,

            time_history: NDArray[float64],

            show_plots: bool
    ) -> None:
        """
        Constructs and renders the full multi-window engine telemetry inspection dashboard.

        Plots side-by-side comparative curves for continuous floating-point and scaled fixed-point
        simulations across three independent figures:
        - Fuel Flow & Rotational Speed
        - Compressor Pressure
        - Exhaust Gas Temperature

        Attaches failure event markers if operational limits were breached, and exports
        high-resolution PNGs at 300 DPI without interactive UI elements.

        Args:
            histories_floating (histories_type): 4-tuple of floating-point reference arrays
                (fuel_flow, speed, pressure, temperature).
            histories_fixed_point_scaled (histories_type): 4-tuple of scaled fixed-point arrays
                (fuel_flow, speed, pressure, temperature).
            time_history (NDArray[float64]): Physical simulation time steps in seconds.
            show_plots (bool): Flag indicating whether to invoke plt.show() to block and display GUI.

        Returns:
            None
        """
        # Unpacks the fuel flow and speed histories.
        fuel_flow_history_floating, speed_history_floating, pressure_history_floating, temperature_history_floating = histories_floating
        fuel_flow_history_fixed_point, speed_history_fixed_point, pressure_history_fixed_point, temperature_history_fixed_point = histories_fixed_point_scaled

        # ------- Plots the datas. -------
        # Fuel Flow and Rotational Speed.
        fuel_flow_and_speed_fig, fuel_flow_and_speed_ax_obj = plt.subplots(1, 1, figsize = (6.8, 4.4))
        fuel_flow_and_speed_ax: Axes = fuel_flow_and_speed_ax_obj

        # Adds Y-axis headroom so the legend sits cleanly above the 90% curve.
        fuel_flow_and_speed_ax.set_ylim(-5, 108)

        self._plot_data_history(
            ax = fuel_flow_and_speed_ax,
            time_history = time_history,
            data_history = fuel_flow_history_floating,
            data_label = "Fuel Flow (Floating)",
            data_linestyle = self._cfg.fuel_flow_floating_linestyle,
            data_color = self._cfg.fuel_flow_floating_color,
            data_linewidth = self._cfg.fuel_flow_floating_linewidth,
            ax_title = "Fuel Flow & Rotational Speed over Time",
            ax_xlabel = "Time [s]",
            ax_ylabel = "[kg/h] / [%]",
            grid_linestyle = self._cfg.fuel_flow_and_speed_grid_linestyle,
            grid_alpha = self._cfg.fuel_flow_and_speed_grid_alpha,
            legend_loc = "upper right",
            ncol = 2  # Makes the legend a compact 2x2 grid!
        )

        self._plot_data_history(
            ax = fuel_flow_and_speed_ax,
            time_history = time_history,
            data_history = fuel_flow_history_fixed_point,
            data_label = "Fuel Flow (Fixed Point)",
            data_linestyle = self._cfg.fuel_flow_fixed_point_linestyle,
            data_color = self._cfg.fuel_flow_fixed_point_color,
            data_linewidth = self._cfg.fuel_flow_fixed_point_linewidth,
            ax_title = "Fuel Flow & Rotational Speed over Time",
            ax_xlabel = "Time [s]",
            ax_ylabel = "[kg/h] / [%]",
            grid_linestyle = self._cfg.fuel_flow_and_speed_grid_linestyle,
            grid_alpha = self._cfg.fuel_flow_and_speed_grid_alpha,
            legend_loc = "upper right",
            ncol = 2
        )

        self._plot_data_history(
            ax = fuel_flow_and_speed_ax,
            time_history = time_history,
            data_history = speed_history_floating,
            data_label = "Rotational Speed (Floating)",
            data_linestyle = self._cfg.speed_floating_linestyle,
            data_color = self._cfg.speed_floating_color,
            data_linewidth = self._cfg.speed_floating_linewidth,
            ax_title = "Fuel Flow & Rotational Speed over Time",
            ax_xlabel = "Time [s]",
            ax_ylabel = "[kg/h] / [%]",
            grid_linestyle = self._cfg.fuel_flow_and_speed_grid_linestyle,
            grid_alpha = self._cfg.fuel_flow_and_speed_grid_alpha,
            legend_loc = "upper right",
            ncol = 2
        )

        self._plot_data_history(
            ax = fuel_flow_and_speed_ax,
            time_history = time_history,
            data_history = speed_history_fixed_point,
            data_label = "Rotational Speed (Fixed Point)",
            data_linestyle = self._cfg.speed_fixed_point_linestyle,
            data_color = self._cfg.speed_fixed_point_color,
            data_linewidth = self._cfg.speed_fixed_point_linewidth,
            ax_title = "Fuel Flow & Rotational Speed over Time",
            ax_xlabel = "Time [s]",
            ax_ylabel = "[kg/h] / [%]",
            grid_linestyle = self._cfg.fuel_flow_and_speed_grid_linestyle,
            grid_alpha = self._cfg.fuel_flow_and_speed_grid_alpha,
            legend_loc = "upper right",
            ncol = 2
        )

        # Compressor Pressure.
        pressure_fig, pressure_ax_obj = plt.subplots(1, 1, figsize = (6.8, 4.4))
        pressure_ax: Axes = pressure_ax_obj

        self._plot_data_history(
            ax = pressure_ax,
            time_history = time_history,
            data_history = pressure_history_floating,
            data_label = "Compressor Pressure (Floating)",
            data_linestyle = self._cfg.pressure_floating_linestyle,
            data_color = self._cfg.pressure_floating_color,
            data_linewidth = self._cfg.pressure_floating_linewidth,
            ax_title = "Compressor Pressure over Time",
            ax_xlabel = "Time [s]",
            ax_ylabel = "[kPa]",
            grid_linestyle = self._cfg.pressure_grid_linestyle,
            grid_alpha = self._cfg.pressure_grid_alpha,
            legend_loc = "lower right"
        )

        self._plot_data_history(
            ax = pressure_ax,
            time_history = time_history,
            data_history = pressure_history_fixed_point,
            data_label = "Compressor Pressure (Fixed Point)",
            data_linestyle = self._cfg.pressure_fixed_point_linestyle,
            data_color = self._cfg.pressure_fixed_point_color,
            data_linewidth = self._cfg.pressure_fixed_point_linewidth,
            ax_title = "Compressor Pressure over Time",
            ax_xlabel = "Time [s]",
            ax_ylabel = "[kPa]",
            grid_linestyle = self._cfg.pressure_grid_linestyle,
            grid_alpha = self._cfg.pressure_grid_alpha,
            legend_loc = "lower right"
        )

        # Exhaust Gas Temperature.
        temperature_fig, temperature_ax_obj = plt.subplots(1, 1, figsize = (6.8, 4.4))
        temperature_ax: Axes = temperature_ax_obj

        self._plot_data_history(
            ax = temperature_ax,
            time_history = time_history,
            data_history = temperature_history_floating,
            data_label = "Exhaust Gas Temperature (Floating)",
            data_linestyle = self._cfg.temperature_floating_linestyle,
            data_color = self._cfg.temperature_floating_color,
            data_linewidth = self._cfg.temperature_floating_linewidth,
            ax_title = "Exhaust Gas Temperature over Time",
            ax_xlabel = "Time [s]",
            ax_ylabel = "[°C]",
            grid_linestyle = self._cfg.temperature_grid_linestyle,
            grid_alpha = self._cfg.temperature_grid_alpha,
            legend_loc = "lower right"
        )

        self._plot_data_history(
            ax = temperature_ax,
            time_history = time_history,
            data_history = temperature_history_fixed_point,
            data_label = "Exhaust Gas Temperature (Fixed Point)",
            data_linestyle = self._cfg.temperature_fixed_point_linestyle,
            data_color = self._cfg.temperature_fixed_point_color,
            data_linewidth = self._cfg.temperature_fixed_point_linewidth,
            ax_title = "Exhaust Gas Temperature over Time",
            ax_xlabel = "Time [s]",
            ax_ylabel = "[°C]",
            grid_linestyle = self._cfg.temperature_grid_linestyle,
            grid_alpha = self._cfg.temperature_grid_alpha,
            legend_loc = "lower right"
        )

        # ------- Finalize layout on standard axes. -------
        fuel_flow_and_speed_fig.tight_layout()
        pressure_fig.tight_layout()
        temperature_fig.tight_layout()

        # ------- Adds markers to the plots -------
        failure_indices: NDArray[int64] = np.where(speed_history_floating > self._cfg.max_speed)[0]
        did_it_fail: bool = (len(failure_indices) > 0)

        axes: list[Axes] = [fuel_flow_and_speed_ax, pressure_ax, temperature_ax]

        if did_it_fail:
            self._add_failure_marker(
                failure_indices = failure_indices,
                time_history = time_history,
                axes = axes
            )

        # ------- Saves Figures. -------
        self._cfg.graph_dir_path.mkdir(
            parents = True,
            exist_ok = True
        )
        figures_to_save: list[tuple[Figure, str]] = [
            (fuel_flow_and_speed_fig, "engine_fuel_flow_and_speed.png"),
            (pressure_fig, "engine_compressor_pressure.png"),
            (temperature_fig, "engine_exhaust_gas_temperature.png"),
        ]
        for fig, file_name in figures_to_save:
            fig.savefig(
                fname = self._cfg.graph_dir_path / file_name,
                dpi = 300,
                bbox_inches = "tight"
            )

        if show_plots:
            plt.show()
        else:
            plt.close("all")

    def run_soc_visualization(
            self,
            soc_smoke_test_results_file_path: Path,
            simulation_step: float,
            fractional_bit_width: int,
            target_speed: float,
            show_plots: bool
    ) -> None:
        """
        Plots the closed-loop RISC-V SoC FADEC response from exported simulation telemetry.

        Loads quantized Q16.16 fuel flow and rotational speed traces from the SoC Cocotb
        CSV output, scales them back into physical engineering units, and renders a
        comparative step-response waveform with the target speed setpoint marker.

        Args:
            soc_smoke_test_results_file_path (Path): Filesystem path to the exported SoC telemetry CSV.
            simulation_step (float): Discrete hardware solver interval (dt) in seconds [s].
            fractional_bit_width (int): Fixed-point fractional bit shift width used for unscaling.
            target_speed (float): Closed-loop rotational speed setpoint [%].
            show_plots (bool): Flag indicating whether to invoke plt.show() to display the figure.

        Returns:
            None
        """
        # Loads and unscales quantized Q16.16 telemetry back to physical engineering units.
        df: DataFrame = pd.read_csv(soc_smoke_test_results_file_path)
        scale_factor: int = 1 << fractional_bit_width

        fuel_flow_history: NDArray[float64] = df["fuel_flow"].to_numpy(dtype = float64) / scale_factor
        speed_history: NDArray[float64] = df["speed"].to_numpy(dtype = float64) / scale_factor
        time_history: NDArray[float64] = np.arange(len(df), dtype = float64) * simulation_step

        # ------- Plots SoC Closed-Loop Telemetry. -------
        soc_fig, soc_ax_obj = plt.subplots(1, 1, figsize = (6.8, 4.4))
        soc_ax: Axes = soc_ax_obj

        self._plot_data_history(
            ax = soc_ax,
            time_history = time_history,
            data_history = fuel_flow_history,
            data_label = "Commanded Fuel Flow (FADEC)",
            data_linestyle = self._cfg.fuel_flow_fixed_point_linestyle,
            data_color = self._cfg.fuel_flow_fixed_point_color,
            data_linewidth = self._cfg.fuel_flow_fixed_point_linewidth,
            ax_title = "RISC-V Closed-Loop FADEC Step Response",
            ax_xlabel = "Time [s]",
            ax_ylabel = "Fuel Flow [kg/h]  /  Spool Speed [%]",
            grid_linestyle = self._cfg.fuel_flow_and_speed_grid_linestyle,
            grid_alpha = self._cfg.fuel_flow_and_speed_grid_alpha,
            legend_loc = "lower right"
        )

        self._plot_data_history(
            ax = soc_ax,
            time_history = time_history,
            data_history = speed_history,
            data_label = "Rotational Speed (Plant)",
            data_linestyle = self._cfg.speed_fixed_point_linestyle,
            data_color = self._cfg.speed_fixed_point_color,
            data_linewidth = self._cfg.speed_fixed_point_linewidth,
            ax_title = "RISC-V Closed-Loop FADEC Step Response",
            ax_xlabel = "Time [s]",
            ax_ylabel = "Fuel Flow [kg/h]  /  Spool Speed [%]",
            grid_linestyle = self._cfg.fuel_flow_and_speed_grid_linestyle,
            grid_alpha = self._cfg.fuel_flow_and_speed_grid_alpha,
            legend_loc = "lower right"
        )

        # Draws horizontal target speed setpoint reference line.
        soc_ax.axhline(
            y = target_speed,
            color = "#DC2626",
            linestyle = ":",
            linewidth = 1.5,
            label = f"Target Setpoint ({target_speed:.1f}%)"
        )
        soc_ax.legend(
            loc = "lower right",
            frameon = True,
            facecolor = "white",
            edgecolor = "#E2E8F0",
            framealpha = 0.95,
            fontsize = 8.5
        )

        soc_fig.tight_layout()

        # ------- Saves & Displays Figure. -------
        self._cfg.graph_dir_path.mkdir(
            parents = True,
            exist_ok = True
        )
        soc_fig.savefig(
            fname = self._cfg.graph_dir_path / "soc_closed_loop_response.png",
            dpi = 300,
            bbox_inches = "tight"
        )

        if show_plots:
            plt.show()
        else:
            plt.close(soc_fig)

    def run_cooling_ratio_visualization(
            self,
            cooling_ratio_calibration_results_file_path: Path,
            show_plots: bool
    ) -> None:
        """
        Plots the cooling-ratio sensitivity sweep (R² vs. r) from calibration CSV output.

        Reads the swept aerodynamic cooling ratio candidates and corresponding EGT
        goodness-of-fit (R²) scores, highlights the optimal peak candidate with a
        vertical marker and legend annotation, and saves the figure at 300 DPI.

        Args:
            cooling_ratio_calibration_results_file_path (Path): Filesystem path to the cooling-ratio sweep CSV.
            show_plots (bool): Flag indicating whether to invoke plt.show() to display the figure.

        Returns:
            None
        """
        # Loads swept cooling-ratio candidates and R² scores.
        df: DataFrame = pd.read_csv(cooling_ratio_calibration_results_file_path)

        cooling_ratio_history: NDArray[float64] = df["cooling_ratio"].to_numpy(dtype = float64)
        r2_history: NDArray[float64] = df["r2"].to_numpy(dtype = float64)

        best_idx: int = int(np.argmax(r2_history))
        best_r: float = float(cooling_ratio_history[best_idx])
        best_r2: float = float(r2_history[best_idx])

        # ------- Plots Sensitivity Sweep. -------
        sweep_fig, sweep_ax_obj = plt.subplots(1, 1, figsize = (6.8, 4.4))
        sweep_ax: Axes = sweep_ax_obj

        self._plot_data_history(
            ax = sweep_ax,
            time_history = cooling_ratio_history,
            data_history = r2_history,
            data_label = "EGT Goodness-of-Fit (R²)",
            data_linestyle = "-",
            data_color = "#0284C7",
            data_linewidth = 2.0,
            ax_title = "Cooling Ratio Profile Likelihood Sweep (SR-30 Benchmark)",
            ax_xlabel = "Cooling Ratio r (K_cool / K_heat) [-]",
            ax_ylabel = "Coefficient of Determination (R²)",
            grid_linestyle = self._cfg.temperature_grid_linestyle,
            grid_alpha = self._cfg.temperature_grid_alpha,
            legend_loc = "best"
        )

        # Highlights the optimal cooling ratio peak.
        sweep_ax.axvline(
            x = best_r,
            color = "#047857",
            linestyle = "--",
            linewidth = 1.5,
            label = f"Optimal r* = {best_r:.2f} (R² = {best_r2:.6f})"
        )
        sweep_ax.scatter(
            x = [best_r],
            y = [best_r2],
            color = "#047857",
            s = 40,
            zorder = 5
        )
        sweep_ax.legend(
            loc = "best",
            frameon = True,
            facecolor = "white",
            edgecolor = "#E2E8F0",
            framealpha = 0.95,
            fontsize = 8.5
        )

        sweep_fig.tight_layout()

        # ------- Saves & Displays Figure. -------
        self._cfg.graph_dir_path.mkdir(
            parents = True,
            exist_ok = True
        )
        sweep_fig.savefig(
            fname = self._cfg.graph_dir_path / "cooling_ratio_sensitivity.png",
            dpi = 300,
            bbox_inches = "tight"
        )

        if show_plots:
            plt.show()
        else:
            plt.close(sweep_fig)

    def run_pareto_visualization(
                self,
                pareto_results_csv_file_path: Path,
                show_plots: bool
        ) -> None:
            """
            Plots the fixed-point Q-format Pareto frontier (SQNR vs. Fractional Bit Width).

            Reads the design-space exploration CSV results, plots the Signal-to-Quantization-Noise
            Ratio (SQNR) curves across fractional bit widths for all physical states, highlights
            the 60 dB target threshold from the research blueprint, and saves the figure at 300 DPI.

            Args:
                pareto_results_csv_file_path (Path): Filesystem path to the Pareto sweep results CSV.
                show_plots (bool): Flag indicating whether to invoke plt.show() to display the figure.

            Returns:
                None
            """
            # Loads Pareto sweep CSV results.
            df: DataFrame = pd.read_csv(pareto_results_csv_file_path)

            frac_bits: NDArray[float64] = df["fractional_bit_width"].to_numpy(dtype = float64)
            speed_sqnr: NDArray[float64] = df["speed_sqnr"].to_numpy(dtype = float64)
            pressure_sqnr: NDArray[float64] = df["pressure_sqnr"].to_numpy(dtype = float64)
            temp_sqnr: NDArray[float64] = df["temperature_sqnr"].to_numpy(dtype = float64)

            # ------- Plots Pareto Frontier. -------
            pareto_fig, pareto_ax_obj = plt.subplots(1, 1, figsize = (6.8, 4.4))
            pareto_ax: Axes = pareto_ax_obj

            pareto_ax.plot(
                frac_bits, speed_sqnr,
                label = "Rotational Speed (N)",
                linestyle = "-", color = "#0369A1", linewidth = 2.0, antialiased = True
            )
            pareto_ax.plot(
                frac_bits, pressure_sqnr,
                label = "Compressor Pressure (P)",
                linestyle = "-", color = "#6B21A8", linewidth = 2.0, antialiased = True
            )
            pareto_ax.plot(
                frac_bits, temp_sqnr,
                label = "Exhaust Gas Temp (EGT)",
                linestyle = "-", color = "#C2410C", linewidth = 2.0, antialiased = True
            )

            self._apply_axes_styling(
                ax = pareto_ax,
                ax_title = "Fixed-Point Q-Format Pareto Frontier (Accuracy vs. Precision)",
                ax_xlabel = "Fractional Bit Width W_frac [-]",
                ax_ylabel = "Signal-to-Quantization-Noise Ratio SQNR [dB]",
                grid_linestyle = "--",
                grid_alpha = 0.5
            )

            # Draws target SQNR threshold line (60 dB from research blueprint).
            pareto_ax.axhline(
                y = 60.0,
                color = "#047857",
                linestyle = "--",
                linewidth = 1.5,
                label = "Target Threshold (60 dB)"
            )

            pareto_ax.legend(
                loc = "lower right",
                frameon = True,
                facecolor = "white",
                edgecolor = "#E2E8F0",
                framealpha = 0.95,
                fontsize = 8.5
            )

            pareto_fig.tight_layout()

            # ------- Saves & Displays Figure. -------
            self._cfg.graph_dir_path.mkdir(
                parents = True,
                exist_ok = True
            )
            pareto_fig.savefig(
                fname = self._cfg.graph_dir_path / "pareto_frontier.png",
                dpi = 300,
                bbox_inches = "tight"
            )

            if show_plots:
                plt.show()
            else:
                plt.close(pareto_fig)