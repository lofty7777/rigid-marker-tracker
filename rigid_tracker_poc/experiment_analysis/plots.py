"""PNG figures for stability, accuracy, filtering and tracking diagnostics."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from .schema import ExperimentData
from .statistics import quat_angle_deg, quat_average


COLORS = {"raw": "#1769aa", "filtered": "#d95f02"}


def _save(fig: plt.Figure, path: Path) -> None:
    fig.savefig(path, dpi=150, bbox_inches="tight", facecolor="white")
    plt.close(fig)


def plot_position_time(data: ExperimentData, output: Path) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(11, 7.5), sharex=True, constrained_layout=True)
    t = data.relative_time_s
    for index, (axis, ax) in enumerate(zip("XYZ", axes)):
        raw = data.raw.mask
        filtered = data.filtered.mask
        if np.any(raw):
            ax.plot(t[raw], data.raw.positions_mm[raw, index], color=COLORS["raw"], lw=1.1, label="raw")
        if np.any(filtered):
            ax.plot(t[filtered], data.filtered.positions_mm[filtered, index], color=COLORS["filtered"], lw=1.35, label="filtered")
        ax.set_ylabel(f"{axis} (mm)")
        ax.grid(alpha=0.25)
        if np.any(raw) or np.any(filtered):
            ax.legend(loc="best")
        else:
            ax.text(0.5, 0.5, "No valid pose", ha="center", va="center", transform=ax.transAxes)
    axes[-1].set_xlabel("Time from first recorded row (s)")
    fig.suptitle("Position vs time (raw and filtered)")
    _save(fig, output)


def plot_rotation_time(data: ExperimentData, output: Path) -> None:
    fig, axes = plt.subplots(3, 1, figsize=(11, 7.5), sharex=True, constrained_layout=True)
    t = data.relative_time_s
    for index, (axis, ax) in enumerate(zip(("Roll (X)", "Pitch (Y)", "Yaw (Z)"), axes)):
        for offset, (name, series) in enumerate((("raw", data.raw), ("filtered", data.filtered))):
            mask = series.mask & np.isfinite(series.rpy_deg[:, index])
            if np.any(mask):
                # Unwrap only for continuous plotting; all reported rotation
                # statistics/accuracy are computed from quaternions.
                values = np.degrees(np.unwrap(np.radians(series.rpy_deg[mask, index])))
                ax.plot(t[mask], values, color=COLORS[name], lw=1.1 if name == "raw" else 1.35, label=name)
        ax.set_ylabel(f"{axis} deg")
        ax.grid(alpha=0.25)
        if ax.lines:
            ax.legend(loc="best")
        else:
            ax.text(0.5, 0.5, "No valid pose", ha="center", va="center", transform=ax.transAxes)
    axes[-1].set_xlabel("Time from first recorded row (s)")
    fig.suptitle("ZYX Euler curves for display only (angles unwrapped)")
    _save(fig, output)


def plot_reprojection_time(data: ExperimentData, output: Path) -> None:
    mask = data.raw.mask
    fig, ax = plt.subplots(figsize=(11, 4.8), constrained_layout=True)
    if np.any(mask):
        t = data.relative_time_s[mask]
        ax.plot(t, data.reprojection_rmse_px[mask], label="RMSE", color="#7b2cbf", lw=1.3)
        ax.plot(t, data.reprojection_max_px[mask], label="max corner error", color="#e76f51", lw=1.0, alpha=0.9)
        ax.legend()
    else:
        ax.text(0.5, 0.5, "No valid pose", ha="center", va="center", transform=ax.transAxes)
    ax.set_xlabel("Time from first recorded row (s)")
    ax.set_ylabel("Pixel reprojection residual (px)")
    ax.set_title("Reprojection residual vs time (not 3-D position error)")
    ax.grid(alpha=0.25)
    _save(fig, output)


def plot_raw_filtered_stability(data: ExperimentData, output: Path) -> None:
    fig, ax = plt.subplots(figsize=(11, 4.8), constrained_layout=True)
    t = data.relative_time_s
    for name, series in (("raw", data.raw), ("filtered", data.filtered)):
        mask = series.mask
        if np.any(mask):
            mean = np.mean(series.positions_mm[mask], axis=0)
            radial = np.linalg.norm(series.positions_mm[mask] - mean, axis=1)
            ax.plot(t[mask], radial, label=f"{name} 3-D deviation", color=COLORS[name], lw=1.1 if name == "raw" else 1.4)
    if not ax.lines:
        ax.text(0.5, 0.5, "No valid pose", ha="center", va="center", transform=ax.transAxes)
    ax.set_xlabel("Time from first recorded row (s)")
    ax.set_ylabel("Distance from each series mean (mm)")
    ax.set_title("Raw vs filtered positional spread (interpret as jitter only for a static experiment)")
    ax.grid(alpha=0.25)
    ax.legend()
    _save(fig, output)


def plot_error_histograms(data: ExperimentData, output: Path) -> None:
    fig, axes = plt.subplots(2, 2, figsize=(11, 7.5), constrained_layout=True)
    for index, axis in enumerate("XYZ"):
        ax = axes.flat[index]
        plotted = False
        for name, series in (("raw", data.raw), ("filtered", data.filtered)):
            mask = series.mask
            if np.any(mask):
                deviation = series.positions_mm[mask, index] - np.mean(series.positions_mm[mask, index])
                ax.hist(deviation, bins="auto", alpha=0.5, label=name, color=COLORS[name], density=True)
                plotted = True
        ax.set_title(f"{axis} deviation from mean")
        ax.set_xlabel("mm")
        ax.set_ylabel("density")
        ax.grid(alpha=0.2)
        if plotted:
            ax.legend()
    ax = axes.flat[3]
    plotted = False
    for name, series in (("raw", data.raw), ("filtered", data.filtered)):
        mask = series.mask
        if np.any(mask):
            mean_q = quat_average(series.quaternions_xyzw[mask])
            angles = [quat_angle_deg(q, mean_q) for q in series.quaternions_xyzw[mask]]
            ax.hist(angles, bins="auto", alpha=0.5, label=name, color=COLORS[name], density=True)
            plotted = True
    ax.set_title("Orientation deviation from mean quaternion")
    ax.set_xlabel("geodesic angle (deg)")
    ax.set_ylabel("density")
    ax.grid(alpha=0.2)
    if plotted:
        ax.legend()
    fig.suptitle("Stability error histograms (raw and filtered)")
    _save(fig, output)


def plot_reprojection_histogram(data: ExperimentData, output: Path) -> None:
    mask = data.raw.mask
    fig, ax = plt.subplots(figsize=(8, 4.8), constrained_layout=True)
    if np.any(mask):
        ax.hist(data.reprojection_rmse_px[mask], bins="auto", color="#7b2cbf", alpha=0.8)
    else:
        ax.text(0.5, 0.5, "No valid pose", ha="center", va="center", transform=ax.transAxes)
    ax.set_xlabel("RMSE (px)")
    ax.set_ylabel("frame count")
    ax.set_title("Raw pose reprojection RMSE distribution")
    ax.grid(alpha=0.2)
    _save(fig, output)


def plot_position_accuracy_windows(data: ExperimentData, output: Path, accuracy: dict[str, Any] | None) -> bool:
    if not accuracy or not accuracy.get("raw", {}).get("available"):
        return False
    condition = accuracy["raw"]["condition"]
    axis = condition["motion_axis"]
    axis_index = "xyz".index(axis)
    actual = condition["actual_signed_distance_mm"]
    raw_initial_rows = accuracy["raw"]["initial_window_rows"]
    fig, ax = plt.subplots(figsize=(10, 4.8), constrained_layout=True)
    for name, series in (("raw", data.raw), ("filtered", data.filtered)):
        item = accuracy.get(name, {})
        if not item.get("available"):
            continue
        initial_rows = item["initial_window_rows"]
        final_rows = item["final_window_rows"]
        row_indices = np.arange(initial_rows[0], initial_rows[1] + 1).tolist() + np.arange(final_rows[0], final_rows[1] + 1).tolist()
        mask = series.mask[row_indices]
        rows = np.asarray(row_indices)[mask]
        if len(rows):
            baseline = item["initial_median_xyz_mm"][axis_index]
            values = series.positions_mm[rows, axis_index] - baseline
            x = np.arange(len(rows))
            ax.scatter(x, values, s=18, alpha=0.6, label=name, color=COLORS[name])
    ax.axhline(0.0, color="#555555", ls="--", lw=1, label="truth initial")
    ax.axhline(actual, color="#222222", ls=":", lw=1.3, label="truth final")
    ax.axvline(len(np.arange(raw_initial_rows[0], raw_initial_rows[1] + 1)) - 0.5, color="#999999", lw=1)
    ax.set_xlabel("Selected baseline/end window samples")
    ax.set_ylabel(f"{axis.upper()} displacement from initial median (mm)")
    ax.set_title("User-conditioned motion check (intermediate truth is not assumed)")
    ax.grid(alpha=0.2)
    ax.legend()
    _save(fig, output)
    return True


def generate_plots(
    data: ExperimentData,
    figures_dir: Path,
    position_accuracy_result: dict[str, Any] | None = None,
) -> list[str]:
    figures_dir.mkdir(parents=True, exist_ok=True)
    generated: list[str] = []
    jobs = [
        ("position_vs_time.png", lambda p: plot_position_time(data, p)),
        ("rotation_vs_time.png", lambda p: plot_rotation_time(data, p)),
        ("reprojection_vs_time.png", lambda p: plot_reprojection_time(data, p)),
        ("raw_filtered_stability.png", lambda p: plot_raw_filtered_stability(data, p)),
        ("error_histograms.png", lambda p: plot_error_histograms(data, p)),
        ("reprojection_histogram.png", lambda p: plot_reprojection_histogram(data, p)),
    ]
    for filename, function in jobs:
        function(figures_dir / filename)
        generated.append(filename)
    if plot_position_accuracy_windows(data, figures_dir / "position_accuracy_windows.png", position_accuracy_result):
        generated.append("position_accuracy_windows.png")
    return generated
