"""Orchestrate analysis and write JSON, CSV summary, PNG figures and Markdown."""

from __future__ import annotations

import csv
import json
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from .accuracy import AccuracyInputError, position_accuracy, rotation_accuracy
from .filtering import filter_phase_lag
from .plots import generate_plots
from .schema import ExperimentData
from .statistics import paired_filter_masks, pose_stability, static_filter_comparison
from .tracking import tracking_stability


@dataclass(frozen=True)
class AnalysisConfig:
    output_dir: Path
    experiment_type: str = "mixed"
    condition: str = ""
    actual_distance_mm: float | None = None
    position_axis: str = "x"
    actual_rotation_deg: float | None = None
    rotation_axis: str = "z"
    rotation_frame: str = "target"
    baseline_samples: int = 10
    end_samples: int = 10
    loss_threshold_s: float = 0.5
    max_lag_ms: float = 300.0


def _unavailable(reason: str) -> dict[str, Any]:
    return {"available": False, "reason": reason}


def analyze_data(data: ExperimentData, config: AnalysisConfig) -> dict[str, Any]:
    raw_stability = pose_stability(data.raw)
    filtered_stability = pose_stability(data.filtered)
    tracking = tracking_stability(data, config.loss_threshold_s)
    static_filter = static_filter_comparison(data)
    phase_lag = filter_phase_lag(data, max_lag_ms=config.max_lag_ms)

    position_result: dict[str, Any] | None = None
    if config.actual_distance_mm is not None:
        position_result = {
            "raw": position_accuracy(
                data.raw,
                config.position_axis,
                config.actual_distance_mm,
                config.baseline_samples,
                config.end_samples,
            )
        }
        if np_any(data.filtered.mask):
            position_result["filtered"] = position_accuracy(
                data.filtered,
                config.position_axis,
                config.actual_distance_mm,
                config.baseline_samples,
                config.end_samples,
            )
        else:
            position_result["filtered"] = _unavailable("没有 filtered=1 的完整滤波姿态")

    rotation_result: dict[str, Any] | None = None
    if config.actual_rotation_deg is not None:
        rotation_result = {
            "raw": rotation_accuracy(
                data.raw,
                config.rotation_axis,
                config.actual_rotation_deg,
                config.rotation_frame,
                config.baseline_samples,
                config.end_samples,
            )
        }
        if np_any(data.filtered.mask):
            rotation_result["filtered"] = rotation_accuracy(
                data.filtered,
                config.rotation_axis,
                config.actual_rotation_deg,
                config.rotation_frame,
                config.baseline_samples,
                config.end_samples,
            )
        else:
            rotation_result["filtered"] = _unavailable("没有 filtered=1 的完整滤波姿态")

    return {
        "metadata": {
            "tool": "rigid_tracker_poc experiment_analysis",
            "schema_version": 1,
            "analyzed_at_local": time.strftime("%Y-%m-%d %H:%M:%S"),
            "source_csv": str(data.path),
            "source_sha256_before_after": data.sha256,
            "source_modified": False,
            "experiment": {
                "type": config.experiment_type,
                "condition": config.condition,
                "analysis_window": "all valid pose rows in the supplied CSV; use a dedicated static file for jitter",
                "baseline_samples": config.baseline_samples,
                "end_samples": config.end_samples,
                "loss_threshold_s": config.loss_threshold_s,
            },
            "units": {
                "position": "mm",
                "rotation": "deg",
                "reprojection": "px",
                "time": "s",
                "quaternion_order": "xyzw",
            },
        },
        "schema_audit": {
            "row_count": data.row_count,
            "columns": list(data.columns),
            "has_independent_fps_column": False,
            "time_column": "time_s",
            "valid_flag_meaning": "1 valid; 0 invalid",
            "filtered_flag_meaning": "1 smoothing enabled; 0 raw copied to filtered columns by the logger",
            "coordinate_note": "XYZ metres in CSV converted to millimetres; orientation uses xyzw quaternion, Euler retained for plots only",
            "warnings": data.warnings,
        },
        "cautions": [
            "Reprojection RMSE/max are image-plane pixel residuals and are not true 3-D position errors.",
            "Without user-supplied physical truth, this report characterizes stability, not absolute accuracy.",
            "Filtered effect uses only rows with filtered=1; raw statistics and filtered statistics are reported separately.",
            "Euler angles in plots are unwrapped only for display; rotation stability/accuracy use quaternions.",
        ],
        "stability": {"raw": raw_stability, "filtered": filtered_stability},
        "position_accuracy": position_result,
        "rotation_accuracy": rotation_result,
        "tracking_stability": tracking,
        "filter_effect": {
            "paired_samples": int(sum(paired_filter_masks(data))),
            "static": static_filter,
            "phase_lag_during_motion": phase_lag,
        },
    }


def np_any(array: Any) -> bool:
    # Tiny local helper keeps this module's public orchestration easy to read.
    return bool(array.any())


def _v(value: Any) -> Any:
    if isinstance(value, (float, int, str, bool)) or value is None:
        return value
    if hasattr(value, "item"):
        return value.item()
    return value


def _flatten_summary(result: dict[str, Any]) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []

    def add(section: str, scope: str, metric: str, unit: str, value: Any, lower: Any = None, upper: Any = None, note: str = "") -> None:
        rows.append({"section": section, "scope": scope, "metric": metric, "unit": unit, "value": _v(value), "lower": _v(lower), "upper": _v(upper), "note": note})

    for scope in ("raw", "filtered"):
        block = result["stability"][scope]
        if not block["position"].get("available"):
            add("stability", scope, "available", "bool", False, note="no valid complete pose")
            continue
        add("stability", scope, "samples", "frames", block["position"]["samples"])
        for axis in "xyz":
            item = block["position"]["axes"][axis]
            for metric in ("mean_mm", "std_mm", "max_abs_deviation_mm", "abs_deviation_p95_mm"):
                add("stability", scope, f"position_{axis}_{metric}", "mm", item[metric])
            add("stability", scope, f"position_{axis}_deviation_ci95_signed", "mm", None, *item["deviation_ci95_signed_mm"])
        for metric, value in block["position"]["composite_3d_deviation"].items():
            if metric != "definition":
                add("stability", scope, f"composite_3d_{metric}", "mm", value)
        orientation = block["orientation"]
        for metric in ("angular_std_deg", "angular_rms_deg", "angular_p95_deg", "angular_max_deg"):
            add("stability", scope, metric, "deg", orientation[metric])
        add("stability", scope, "angular_ci95", "deg", None, *orientation["angular_ci95_deg"])

    tracking = result["tracking_stability"]
    for metric, value in tracking["frame_counts"].items():
        add("tracking", "all", metric, "ratio" if "ratio" in metric or "percent" in metric else "frames", value)
    for key, label in (("raw_rmse", "reprojection_rmse"), ("raw_max", "reprojection_max")):
        for metric, value in tracking["reprojection_px"][key].items():
            add("tracking", "raw", f"{label}_{metric}", "px", value)
    for count, frames in tracking["visible_marker_count_distribution"]["all_frames"].items():
        add("tracking", "all", f"visible_{count}_markers", "frames", frames)
    timing = tracking["timing"]
    add("tracking", "all", "mean_processed_fps", "Hz", timing["mean_processed_fps_from_total_span"])
    for block_name in ("frame_interval_s", "derived_instantaneous_fps"):
        for metric, value in timing[block_name].items():
            if metric not in ("count",):
                add("tracking", "all", f"{block_name}_{metric}", "s/Hz", value)
    loss = tracking["loss_and_recovery"]
    for metric in ("invalid_episode_count", "recovered_episode_count", "unrecovered_at_end_count", "long_loss_count", "long_loss_total_gap_s", "longest_gap_s"):
        add("tracking", "all", metric, "s" if metric.endswith("_s") else "count", loss[metric])

    for kind, key, unit in (("position_accuracy", "position_accuracy", "mm"), ("rotation_accuracy", "rotation_accuracy", "deg")):
        result_block = result[key]
        if not result_block:
            add(kind, "all", "available", "bool", False, note="no physical truth supplied")
            continue
        for scope in ("raw", "filtered"):
            item = result_block[scope]
            if not item.get("available"):
                add(kind, scope, "available", "bool", False, note=item.get("reason", ""))
                continue
            if key == "position_accuracy":
                for axis, value in item["axis_error_mm"].items():
                    add(kind, scope, f"axis_error_{axis}", "mm", value)
                for metric in ("vector_mae_mm", "vector_rmse_mm", "vector_max_abs_error_mm"):
                    add(kind, scope, metric, "mm", item[metric])
                for metric in ("mae_mm", "rmse_mm", "max_abs_mm"):
                    add(kind, scope, f"window_sample_{metric}", "mm", item["window_sample_error"][metric])
                for metric in ("slope", "intercept_mm", "r_squared"):
                    add(kind, scope, f"linear_fit_{metric}", "mm_or_ratio", item["linear_fit"][metric])
            else:
                for metric in ("angular_error_deg", "measured_signed_axis_angle_deg", "signed_axis_angle_error_deg"):
                    add(kind, scope, metric, "deg", item[metric])
                for axis, value in item["error_rotation_vector_deg"].items():
                    add(kind, scope, f"quaternion_error_vector_{axis}", "deg", value)

    static = result["filter_effect"]["static"]
    if static.get("available"):
        for scope in ("raw", "filtered"):
            add("filter_static", scope, "samples", "frames", static["paired_samples"])
            for metric in ("composite_position_rms_mm", "composite_position_p95_mm", "orientation_angular_rms_deg", "orientation_angular_p95_deg"):
                if metric.startswith("composite"):
                    value = static[scope]["position"]["composite_3d_deviation"][metric.removeprefix("composite_position_")]
                else:
                    value = static[scope]["orientation"][metric.removeprefix("orientation_")]
                add("filter_static", scope, metric, "deg" if metric.endswith("deg") else "mm", value)
        for metric, value in static["improvement"].items():
            add("filter_static", "comparison", metric, "percent", value)
    else:
        add("filter_static", "comparison", "available", "bool", False, note=static.get("reason", ""))

    lag = result["filter_effect"]["phase_lag_during_motion"]
    if lag.get("available"):
        for axis, item in lag["position_axes"].items():
            if item["applicable"]:
                add("phase_lag", f"position_{axis}", "lag_ms", "ms", item["lag_ms"], note=f"correlation={item['normalized_correlation']:.4f}")
            else:
                add("phase_lag", f"position_{axis}", "applicable", "bool", False, note=item["reason"])
        rotation = lag["rotation"]
        if rotation["applicable"]:
            add("phase_lag", "rotation", "lag_ms", "ms", rotation["lag_ms"], note=f"correlation={rotation['normalized_correlation']:.4f}")
        else:
            add("phase_lag", "rotation", "applicable", "bool", False, note=rotation["reason"])
    else:
        add("phase_lag", "comparison", "available", "bool", False, note=lag.get("reason", ""))
    return rows


def _fmt(value: Any, digits: int = 3, signed: bool = False) -> str:
    if value is None:
        return "—"
    if isinstance(value, (int,)) and not isinstance(value, bool):
        return str(value)
    if isinstance(value, float):
        if signed:
            return f"{value:+.{digits}f}"
        return f"{value:.{digits}f}"
    return str(value)


def _write_summary_csv(rows: list[dict[str, Any]], path: Path) -> None:
    columns = ["section", "scope", "metric", "unit", "value", "lower", "upper", "note"]
    with path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def build_markdown(result: dict[str, Any]) -> str:
    meta = result["metadata"]
    tracking = result["tracking_stability"]
    timing = tracking["timing"]
    lines: list[str] = [
        "# 真实实验数据分析报告",
        "",
        f"- 源 CSV：`{meta['source_csv']}`",
        f"- SHA-256：`{meta['source_sha256_before_after']}`（分析前后相同，源文件未修改）",
        f"- 分析时间：{meta['analyzed_at_local']}",
        f"- 实验类型/条件：`{meta['experiment']['type']}` / {meta['experiment']['condition'] or '未填写'}",
        "- 单位：位置 mm、旋转 deg、重投影 px、时间 s；四元数顺序 xyzw。",
        "",
        "> 重投影误差是图像角点的像素拟合残差，**不是真实三维位置误差**。没有物理真值时，本报告只评价稳定性，不声称绝对精度。",
        "",
        "## CSV schema 核对",
        "",
        "实际字段按名字读取，不依赖列顺序。CSV 有 `time_s`，**没有独立 FPS 列**，所以帧间隔来自相邻 `time_s`，FPS 由 `1/帧间隔` 推导。`filtered` 是滤波启用标志；滤波关闭时记录器会把原始值复制到 `filtered_*`，本分析只把 `filtered=1` 的帧用于滤波效果比较。",
        "",
    ]
    for warning in result["schema_audit"]["warnings"]:
        lines.append(f"- 提示：{warning}")
    lines.extend(["", "## 一、静止稳定性（原始与滤波分开）", "", "只有专用静止实验中的以下离散度才应解释为静止抖动。", "", "### 位置", "", "| 数据 | 轴 | 样本 | 均值 mm | 标准差 mm | 最大绝对偏差 mm | 偏差95%中心区间 mm | 绝对偏差P95 mm |", "|---|---|---:|---:|---:|---:|---:|---:|"])
    for scope, label in (("raw", "原始"), ("filtered", "滤波")):
        block = result["stability"][scope]["position"]
        if not block.get("available"):
            lines.append(f"| {label} | — | 0 | — | — | — | — | — |")
            continue
        for axis in "xyz":
            item = block["axes"][axis]
            ci = item["deviation_ci95_signed_mm"]
            lines.append(f"| {label} | {axis.upper()} | {block['samples']} | {_fmt(item['mean_mm'])} | {_fmt(item['std_mm'])} | {_fmt(item['max_abs_deviation_mm'])} | [{_fmt(ci[0])}, {_fmt(ci[1])}] | {_fmt(item['abs_deviation_p95_mm'])} |")
    lines.extend(["", "三维合成抖动定义为每个样本到 XYZ 均值的欧氏距离：", "", "| 数据 | RMS mm | 均值 mm | P95 mm | 最大 mm |", "|---|---:|---:|---:|---:|"])
    for scope, label in (("raw", "原始"), ("filtered", "滤波")):
        block = result["stability"][scope]["position"]
        if block.get("available"):
            c = block["composite_3d_deviation"]
            lines.append(f"| {label} | {_fmt(c['rms_mm'])} | {_fmt(c['mean_mm'])} | {_fmt(c['p95_mm'])} | {_fmt(c['max_mm'])} |")
        else:
            lines.append(f"| {label} | — | — | — | — |")
    lines.extend(["", "### 姿态（四元数测地角）", "", "| 数据 | 有效帧 | 角度标准差 ° | 角度 RMS ° | 95%角度偏差 ° | 最大角度偏差 ° |", "|---|---:|---:|---:|---:|---:|"])
    for scope, label in (("raw", "原始"), ("filtered", "滤波")):
        item = result["stability"][scope]["orientation"]
        if item.get("available"):
            lines.append(f"| {label} | {item['samples']} | {_fmt(item['angular_std_deg'])} | {_fmt(item['angular_rms_deg'])} | {_fmt(item['angular_p95_deg'])} | {_fmt(item['angular_max_deg'])} |")
        else:
            lines.append(f"| {label} | 0 | — | — | — | — |")
    lines.extend(["", "姿态角偏差为每帧四元数到本序列 Markley 四元数均值的测地角；四元数 `q` 与 `-q` 等价。", "", "## 二、位置准确度分析", ""])
    position = result["position_accuracy"]
    if not position:
        lines.extend(["**未提供实际移动距离，因此未计算或声称位置准确度。** 使用 `--actual-distance-mm` 和 `--position-axis` 提供实验条件。", ""])
    else:
        raw_condition = position["raw"]["condition"]
        lines.extend([
            f"条件：沿 **{raw_condition['motion_axis'].upper()}** 轴输入实际有符号位移 **{raw_condition['actual_signed_distance_mm']:+g} mm**。初始窗口 {raw_condition['baseline_samples']} 帧、结束窗口 {raw_condition['end_samples']} 帧；初态真值为0，末态真值为输入位移。中间未输入真值的样本不参与准确度声称。",
            "",
            "| 数据 | 误差X mm | 误差Y mm | 误差Z mm | 向量MAE mm | 向量RMSE mm | 最大绝对分量 mm | 窗口样本MAE mm | 样本RMSE mm | 斜率 | R² |",
            "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
        ])
        for scope, label in (("raw", "原始"), ("filtered", "滤波")):
            item = position[scope]
            if not item.get("available"):
                lines.append(f"| {label} | — | — | — | — | — | — | — | — | — | — |")
                continue
            e = item["axis_error_mm"]
            fit = item["linear_fit"]
            win = item["window_sample_error"]
            lines.append(f"| {label} | {_fmt(e['x'],3,True)} | {_fmt(e['y'],3,True)} | {_fmt(e['z'],3,True)} | {_fmt(item['vector_mae_mm'])} | {_fmt(item['vector_rmse_mm'])} | {_fmt(item['vector_max_abs_error_mm'])} | {_fmt(win['mae_mm'])} | {_fmt(win['rmse_mm'])} | {_fmt(fit['slope'],5)} | {_fmt(fit['r_squared'],5)} |")
        lines.extend(["", "向量误差以 `末窗口中位位移 − 真值位移向量` 计算；MAE/RMSE/最大绝对误差同时给出3个位移分量版本和初末窗口样本版本。线性拟合使用所选轴的初态0与末态实际位移两个真值水平。", ""])

    rotation = result["rotation_accuracy"]
    lines.extend(["## 三、旋转准确度分析", ""])
    if not rotation:
        lines.extend(["**未提供实际旋转角度，因此未计算绝对旋转准确度。** 使用 `--actual-rotation-deg`、`--rotation-axis` 和 `--rotation-frame`。", ""])
    else:
        cond = rotation["raw"]["condition"]
        lines.extend([
            f"条件：绕 **{cond['rotation_axis'].upper()}** 轴、在 **{cond['rotation_frame']}** 相对坐标系中旋转 **{cond['actual_signed_angle_deg']:+g}°**。旋转误差由实际轴角四元数与测量相对四元数的测地角计算，不把三个欧拉角直接相减。",
            "",
            "| 数据 | 四元数角误差 ° | 实测有符号轴角 ° | 轴角偏差 ° | 误差旋转向量 X/Y/Z ° |",
            "|---|---:|---:|---:|---:|",
        ])
        for scope, label in (("raw", "原始"), ("filtered", "滤波")):
            item = rotation[scope]
            if not item.get("available"):
                lines.append(f"| {label} | — | — | — | — |")
                continue
            vector = item["error_rotation_vector_deg"]
            lines.append(f"| {label} | {_fmt(item['angular_error_deg'])} | {_fmt(item['measured_signed_axis_angle_deg'],3,True)} | {_fmt(item['signed_axis_angle_error_deg'],3,True)} | {_fmt(vector['x'],3,True)} / {_fmt(vector['y'],3,True)} / {_fmt(vector['z'],3,True)} |")
        lines.append("")

    fc = tracking["frame_counts"]
    repro = tracking["reprojection_px"]
    lines.extend([
        "## 四、追踪稳定性",
        "",
        f"- 总记录行：{fc['total_rows']}；有效帧：{fc['valid_rows']}；无效帧：{fc['invalid_frames']}；有效姿态比例：{_fmt(fc['valid_percent'])}%。",
        f"- 无效原因：`{json.dumps(tracking['reasons']['invalid'], ensure_ascii=False)}`。",
        "",
        "| 重投影像素统计 | 数量 | 均值 | 标准差 | 最小 | 中位 | P95 | 最大 |",
        "|---|---:|---:|---:|---:|---:|---:|---:|",
    ])
    for label, key in (("RMSE px", "raw_rmse"), ("最大角点误差 px", "raw_max")):
        d = repro[key]
        lines.append(f"| {label} | {d['count']} | {_fmt(d['mean'])} | {_fmt(d['std'])} | {_fmt(d['min'])} | {_fmt(d['median'])} | {_fmt(d['p95'])} | {_fmt(d['max'])} |")
    lines.extend(["", f"可见标记数量分布（全部行）：`{json.dumps(tracking['visible_marker_count_distribution']['all_frames'], ensure_ascii=False)}`。", "", "| 时间指标 | 均值 | 标准差 | 最小 | 中位 | P95 | 最大 | 样本数 |", "|---|---:|---:|---:|---:|---:|---:|---:|"])
    for label, key in (("帧间隔 s", "frame_interval_s"), ("派生瞬时 FPS", "derived_instantaneous_fps")):
        d = tracking["timing"][key]
        lines.append(f"| {label} | {_fmt(d['mean'])} | {_fmt(d['std'])} | {_fmt(d['min'])} | {_fmt(d['median'])} | {_fmt(d['p95'])} | {_fmt(d['max'])} | {d['count']} |")
    loss = tracking["loss_and_recovery"]
    lines.extend([
        "",
        f"总跨度平均处理帧率：{_fmt(timing['mean_processed_fps_from_total_span'],3)} FPS。无效连续段共 {loss['invalid_episode_count']} 次，其中已恢复 {loss['recovered_episode_count']} 次；≥{loss['loss_threshold_s']:g} s 的长时丢失 {loss['long_loss_count']} 次，长时丢失累计间隔 {_fmt(loss['long_loss_total_gap_s'])} s，最长跟踪间隔 {_fmt(loss['longest_gap_s'])} s。",
        "",
        "## 五、滤波效果比较",
        "",
    ])
    static = result["filter_effect"]["static"]
    if static.get("available"):
        lines.extend([
            f"仅在 `filtered=1` 的 {static['paired_samples']} 个配对有效帧上比较：",
            "",
            "| 数据 | 三维位置抖动 RMS mm | 姿态角抖动 RMS ° |",
            "|---|---:|---:|",
            f"| 原始 | {_fmt(static['raw']['position']['composite_3d_deviation']['rms_mm'])} | {_fmt(static['raw']['orientation']['angular_rms_deg'])} |",
            f"| 滤波 | {_fmt(static['filtered']['position']['composite_3d_deviation']['rms_mm'])} | {_fmt(static['filtered']['orientation']['angular_rms_deg'])} |",
            "",
            f"相对原始序列，位置合成抖动降低 {_fmt(static['improvement']['composite_position_rms_reduction_percent'])}%，姿态角抖动降低 {_fmt(static['improvement']['angular_rms_reduction_percent'])}%。这些是抖动比较；只有静止数据才应称为静止抖动。",
            "",
        ])
    else:
        lines.extend([f"静止滤波比较不可用：{static.get('reason', '')}。不能把 `filtered=0` 时复制的列当作滤波效果。", ""])
    lag = result["filter_effect"]["phase_lag_during_motion"]
    if lag.get("available"):
        lines.extend(["运动相位滞后估计（原始速度与滤波速度互相关；正值表示滤波更晚）：", ""])
        for axis, item in lag["position_axes"].items():
            if item["applicable"]:
                lines.append(f"- 位置 {axis.upper()}：{_fmt(item['lag_ms'])} ms，归一化相关 {_fmt(item['normalized_correlation'])}。")
            else:
                lines.append(f"- 位置 {axis.upper()}：不适用（运动范围或速度不足）。")
        rot = lag["rotation"]
        lines.append(f"- 旋转：{_fmt(rot['lag_ms'])} ms，归一化相关 {_fmt(rot['normalized_correlation'])}。" if rot["applicable"] else "- 旋转：不适用（旋转范围或角速度不足）。")
        lines.extend(["", f"注意：{lag['caveat']}。", ""])
    else:
        lines.extend([f"运动相位滞后不可用：{lag.get('reason', '')}。", ""])

    lines.extend(["## 六、可视化", "", "以下 PNG 均由分析器从只读加载的数据生成；Euler 曲线仅为显示需要做了相位展开，旋转统计不使用欧拉差值。", ""])
    for figure in result["outputs"]["figures"]:
        lines.extend([f"### {figure}", "", f"![{figure}](figures/{figure})", ""])
    lines.extend(["## 七、输出文件", "", "- `analysis.json`：完整嵌套统计结果、方法、条件、schema 与注意事项。", "- `statistics_summary.csv`：扁平统计摘要，UTF-8 BOM，可直接用 Excel 打开。", "- `figures/*.png`：位置、姿态、重投影、滤波对比、误差直方图；提供位置真值时另有准确度窗口图。", "- `report.md`：本报告。", ""])
    return "\n".join(lines)


def run_analysis(data: ExperimentData, config: AnalysisConfig) -> tuple[Path, dict[str, Any]]:
    output = config.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    result = analyze_data(data, config)
    figures = generate_plots(data, output / "figures", result.get("position_accuracy"))
    result["outputs"] = {
        "json": "analysis.json",
        "csv_summary": "statistics_summary.csv",
        "markdown": "report.md",
        "figures_directory": "figures",
        "figures": figures,
    }
    json_path = output / "analysis.json"
    json_path.write_text(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")
    _write_summary_csv(_flatten_summary(result), output / "statistics_summary.csv")
    (output / "report.md").write_text(build_markdown(result), encoding="utf-8")
    return output, result
