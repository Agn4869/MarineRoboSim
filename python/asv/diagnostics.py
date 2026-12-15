"""ASV 仿真历史诊断工具。

运行方式示例：

```
python -m asv.diagnostics --history simulation_history.jsonl --out diagnostics
```

该工具不参与仿真闭环，只读取 history，生成排查图和中文摘要。它的目标是
在模型发散、控制饱和或路径误差不收敛时，快速指出应该先看哪一层。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
from typing import Any, Iterable


@dataclass(frozen=True)
class DiagnosticThresholds:
    """诊断阈值。

    这些阈值不是物理上唯一正确的边界，而是默认 ASV 路径跟踪仿真的
    “第一道报警线”。后续换船型或换执行器时，可以通过 CLI 参数调整。
    """

    max_abs_u_mps: float = 5.0
    max_abs_v_mps: float = 3.0
    max_abs_r_radps: float = 2.0
    max_abs_beta_deg: float = 45.0
    rudder_saturation_deg: float = 19.9
    rudder_saturation_ratio: float = 0.25
    final_distance_warn_m: float = 5.0
    cross_track_warn_m: float = 8.0


@dataclass(frozen=True)
class DiagnosticFinding:
    """单条诊断发现。"""

    severity: str
    code: str
    message: str

    def to_dict(self) -> dict[str, str]:
        return {"severity": self.severity, "code": self.code, "message": self.message}


def load_history(path: str | Path) -> list[dict[str, Any]]:
    """读取 JSON Lines 格式的仿真历史。"""

    source = Path(path)
    items: list[dict[str, Any]] = []
    with source.open("r", encoding="utf-8") as f:
        for line_no, line in enumerate(f, start=1):
            stripped = line.strip()
            if not stripped:
                continue
            try:
                items.append(json.loads(stripped))
            except json.JSONDecodeError as exc:
                raise ValueError(f"{source}:{line_no} 不是合法 JSON Lines") from exc
    return items


def get_nested(item: dict[str, Any], path: str, default: Any = math.nan) -> Any:
    """按 ``a.b.c`` 形式读取嵌套字段。"""

    current: Any = item
    for key in path.split("."):
        if not isinstance(current, dict) or key not in current:
            return default
        current = current[key]
    return current


def numeric_series(history: list[dict[str, Any]], path: str) -> list[float]:
    """提取数值序列；缺失或非数值项记为 NaN，便于统一报警。"""

    values: list[float] = []
    for item in history:
        raw = get_nested(item, path)
        try:
            values.append(float(raw))
        except (TypeError, ValueError):
            values.append(math.nan)
    return values


def _finite_values(values: Iterable[float]) -> list[float]:
    return [value for value in values if math.isfinite(value)]


def _max_abs(values: list[float]) -> float:
    finite = _finite_values(values)
    if not finite:
        return math.nan
    return max(abs(value) for value in finite)


def _flatten_numbers(value: Any, prefix: str = "") -> Iterable[tuple[str, float]]:
    if isinstance(value, dict):
        for key, child in value.items():
            child_prefix = f"{prefix}.{key}" if prefix else str(key)
            yield from _flatten_numbers(child, child_prefix)
    elif isinstance(value, list):
        for index, child in enumerate(value):
            child_prefix = f"{prefix}[{index}]"
            yield from _flatten_numbers(child, child_prefix)
    elif isinstance(value, (int, float)):
        yield prefix, float(value)


def summarize_history(
    history: list[dict[str, Any]],
    thresholds: DiagnosticThresholds | None = None,
) -> dict[str, Any]:
    """生成诊断摘要和报警项。"""

    thresholds = thresholds or DiagnosticThresholds()
    findings: list[DiagnosticFinding] = []
    if not history:
        return {
            "steps": 0,
            "finished": False,
            "sim_time_s": 0.0,
            "metrics": {},
            "findings": [
                DiagnosticFinding("fail", "empty_history", "history 为空，无法诊断。").to_dict()
            ],
        }

    nonfinite: list[str] = []
    for index, item in enumerate(history):
        for path, value in _flatten_numbers(item):
            if not math.isfinite(value):
                nonfinite.append(f"step={index} {path}")
                if len(nonfinite) >= 5:
                    break
        if len(nonfinite) >= 5:
            break
    if nonfinite:
        findings.append(
            DiagnosticFinding(
                "fail",
                "nonfinite",
                "发现 NaN/Inf，优先检查模型动力学、积分步长和控制输入：" + "; ".join(nonfinite),
            )
        )

    final = history[-1]
    finished = bool(final.get("finished", False))
    sim_time_s = float(final.get("sim_time_s", 0.0))
    u = numeric_series(history, "state.u")
    v = numeric_series(history, "state.v")
    r = numeric_series(history, "state.r")
    beta = numeric_series(history, "state.beta_deg")
    rudder = numeric_series(history, "control.rudder_deg")
    cross_track = numeric_series(history, "guidance.path_error.cross_track_m")
    distance = numeric_series(history, "guidance.path_error.distance_to_target_m")
    yaw_error = numeric_series(history, "control.yaw_error_deg")

    max_u = _max_abs(u)
    max_v = _max_abs(v)
    max_r = _max_abs(r)
    max_beta = _max_abs(beta)
    max_cross_track = _max_abs(cross_track)
    max_yaw_error = _max_abs(yaw_error)
    final_distance = float(get_nested(final, "guidance.path_error.distance_to_target_m", math.nan))
    final_cross_track = float(get_nested(final, "guidance.path_error.cross_track_m", math.nan))

    checks = [
        (max_u, thresholds.max_abs_u_mps, "max_u", "纵向速度 u 过大，优先检查推力 Xprop/rpm、纵向阻尼符号和 dt。"),
        (max_v, thresholds.max_abs_v_mps, "max_v", "横向速度 v 过大，优先检查 sway/yaw 耦合项和水流叠加。"),
        (max_r, thresholds.max_abs_r_radps, "max_r", "艏摇角速度 r 过大，优先检查舵角、NDisturb、N 系数和 PID。"),
        (max_beta, thresholds.max_abs_beta_deg, "max_beta", "漂角 beta 过大，优先检查横荡模型、航迹角计算和水流方向。"),
        (
            max_cross_track,
            thresholds.cross_track_warn_m,
            "cross_track",
            "横向误差峰值较大，优先检查 LOS/ALOS、航点切换和艏向控制。",
        ),
    ]
    for value, limit, code, message in checks:
        if math.isfinite(value) and value > limit:
            findings.append(DiagnosticFinding("warn", code, f"{message} 当前最大绝对值={value:.3f}，阈值={limit:.3f}。"))

    finite_rudder = _finite_values(rudder)
    if finite_rudder:
        saturated = [value for value in finite_rudder if abs(value) >= thresholds.rudder_saturation_deg]
        saturation_ratio = len(saturated) / len(finite_rudder)
        if saturation_ratio > thresholds.rudder_saturation_ratio:
            findings.append(
                DiagnosticFinding(
                    "warn",
                    "rudder_saturation",
                    f"舵角长时间贴近限幅，比例={saturation_ratio:.1%}。优先检查 PID、期望艏向跳变和罗盘测量。",
                )
            )
    else:
        saturation_ratio = math.nan

    if not finished:
        findings.append(DiagnosticFinding("warn", "not_finished", "仿真时长结束时仍未到达最后航点。"))
    elif math.isfinite(final_distance) and final_distance > thresholds.final_distance_warn_m:
        findings.append(
            DiagnosticFinding(
                "warn",
                "final_distance",
                f"虽然 finished=True，但末端距目标 {final_distance:.3f} m，超过阈值 {thresholds.final_distance_warn_m:.3f} m。",
            )
        )

    if not findings:
        findings.append(DiagnosticFinding("ok", "stable", "未发现 NaN/Inf、明显速度发散或长期舵角饱和。"))

    metrics = {
        "max_abs_u_mps": max_u,
        "max_abs_v_mps": max_v,
        "max_abs_r_radps": max_r,
        "max_abs_beta_deg": max_beta,
        "max_abs_cross_track_m": max_cross_track,
        "max_abs_yaw_error_deg": max_yaw_error,
        "rudder_saturation_ratio": saturation_ratio,
        "final_distance_m": final_distance,
        "final_cross_track_m": final_cross_track,
        "final_x_m": float(get_nested(final, "state.x", math.nan)),
        "final_y_m": float(get_nested(final, "state.y", math.nan)),
        "final_yaw_deg": float(get_nested(final, "state.yaw_deg", math.nan)),
    }
    return {
        "steps": len(history),
        "finished": finished,
        "sim_time_s": sim_time_s,
        "sim_profile": final.get("sim_profile", ""),
        "model_type": final.get("model_type", ""),
        "metrics": metrics,
        "findings": [finding.to_dict() for finding in findings],
    }


def _ordered_unique_targets(history: list[dict[str, Any]]) -> list[tuple[float, float]]:
    targets: list[tuple[float, float]] = []
    for item in history:
        raw = get_nested(item, "guidance.path_error.target", None)
        if not isinstance(raw, list) or len(raw) != 2:
            continue
        target = (float(raw[0]), float(raw[1]))
        if not targets or target != targets[-1]:
            targets.append(target)
    return targets


def generate_plots(history: list[dict[str, Any]], out_dir: str | Path) -> list[Path]:
    """生成轨迹、运动状态、艏向控制和路径误差图。"""

    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    output = Path(out_dir)
    output.mkdir(parents=True, exist_ok=True)
    t = numeric_series(history, "sim_time_s")
    xs = numeric_series(history, "state.x")
    ys = numeric_series(history, "state.y")
    final = history[-1]
    generated: list[Path] = []

    track_path = output / "track.png"
    fig, ax = plt.subplots(figsize=(8.5, 7.0), dpi=150)
    ax.plot(xs, ys, color="#1565c0", linewidth=2.0, label="ASV track")
    targets = _ordered_unique_targets(history)
    if xs and ys and targets:
        path_x = [xs[0]] + [point[0] for point in targets]
        path_y = [ys[0]] + [point[1] for point in targets]
        ax.plot(path_x, path_y, "--", color="#7a7a7a", linewidth=1.4, label="Waypoints")
        ax.scatter(path_x, path_y, s=34, color="#222222", zorder=4)
        for idx, (x, y) in enumerate(zip(path_x, path_y)):
            label = "S" if idx == 0 else f"WP{idx}"
            ax.annotate(label, (x, y), xytext=(5, 5), textcoords="offset points", fontsize=8)
    ax.scatter(xs[0], ys[0], s=64, color="#2e7d32", marker="o", zorder=5, label="Start")
    ax.scatter(xs[-1], ys[-1], s=72, color="#c62828", marker="x", linewidths=2.0, zorder=5, label="Finish")
    ax.set_title("ASV path following track")
    ax.set_xlabel("East x (m)")
    ax.set_ylabel("North y (m)")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, linestyle=":", alpha=0.65)
    ax.legend(loc="best")
    fig.tight_layout()
    fig.savefig(track_path, bbox_inches="tight")
    plt.close(fig)
    generated.append(track_path)

    kinematics_path = output / "kinematics.png"
    fig, axes = plt.subplots(4, 1, figsize=(9.0, 8.0), dpi=150, sharex=True)
    for ax, path, label, color in [
        (axes[0], "state.u", "u (m/s)", "#1565c0"),
        (axes[1], "state.v", "v (m/s)", "#00897b"),
        (axes[2], "state.r", "r (rad/s)", "#6a1b9a"),
        (axes[3], "state.beta_deg", "beta (deg)", "#ef6c00"),
    ]:
        ax.plot(t, numeric_series(history, path), color=color, linewidth=1.5)
        ax.set_ylabel(label)
        ax.grid(True, linestyle=":", alpha=0.6)
    axes[-1].set_xlabel("Time (s)")
    fig.suptitle("Kinematics and sideslip")
    fig.tight_layout()
    fig.savefig(kinematics_path, bbox_inches="tight")
    plt.close(fig)
    generated.append(kinematics_path)

    heading_path = output / "heading_control.png"
    fig, axes = plt.subplots(2, 1, figsize=(9.0, 6.2), dpi=150, sharex=True)
    axes[0].plot(t, numeric_series(history, "state.yaw_deg"), label="yaw", color="#1565c0")
    axes[0].plot(t, numeric_series(history, "guidance.desired_yaw_deg"), label="desired", color="#c62828", alpha=0.85)
    axes[0].plot(t, numeric_series(history, "state.compass_yaw_deg"), label="compass", color="#6a1b9a", alpha=0.7)
    axes[0].set_ylabel("Heading (deg)")
    axes[0].legend(loc="best")
    axes[0].grid(True, linestyle=":", alpha=0.6)
    axes[1].plot(t, numeric_series(history, "control.rudder_deg"), label="rudder", color="#ef6c00")
    axes[1].plot(t, numeric_series(history, "control.yaw_error_deg"), label="yaw error", color="#455a64", alpha=0.75)
    axes[1].set_ylabel("Control (deg)")
    axes[1].set_xlabel("Time (s)")
    axes[1].legend(loc="best")
    axes[1].grid(True, linestyle=":", alpha=0.6)
    fig.suptitle("Heading guidance and rudder control")
    fig.tight_layout()
    fig.savefig(heading_path, bbox_inches="tight")
    plt.close(fig)
    generated.append(heading_path)

    path_error_path = output / "path_error.png"
    fig, axes = plt.subplots(3, 1, figsize=(9.0, 7.0), dpi=150, sharex=True)
    axes[0].plot(t, numeric_series(history, "guidance.path_error.cross_track_m"), color="#1565c0")
    axes[0].set_ylabel("Cross-track (m)")
    axes[1].plot(t, numeric_series(history, "guidance.path_error.distance_to_target_m"), color="#2e7d32")
    axes[1].set_ylabel("Distance (m)")
    axes[2].plot(t, numeric_series(history, "guidance.estimated_sideslip_deg"), color="#ef6c00")
    axes[2].set_ylabel("hatAlpha (deg)")
    axes[2].set_xlabel("Time (s)")
    for ax in axes:
        ax.grid(True, linestyle=":", alpha=0.6)
    fig.suptitle("Path error and ALOS state")
    fig.tight_layout()
    fig.savefig(path_error_path, bbox_inches="tight")
    plt.close(fig)
    generated.append(path_error_path)

    return generated


def write_report(summary: dict[str, Any], plot_paths: list[Path], out_dir: str | Path) -> Path:
    """写出中文诊断摘要。"""

    output = Path(out_dir)
    output.mkdir(parents=True, exist_ok=True)
    metrics = summary["metrics"]
    lines = [
        "# ASV 仿真诊断摘要",
        "",
        "## 基本信息",
        "",
        f"- profile: `{summary.get('sim_profile', '')}`",
        f"- model: `{summary.get('model_type', '')}`",
        f"- steps: `{summary['steps']}`",
        f"- sim_time_s: `{summary['sim_time_s']:.3f}`",
        f"- finished: `{summary['finished']}`",
        "",
        "## 关键指标",
        "",
        f"- max_abs_u_mps: `{metrics.get('max_abs_u_mps', math.nan):.3f}`",
        f"- max_abs_v_mps: `{metrics.get('max_abs_v_mps', math.nan):.3f}`",
        f"- max_abs_r_radps: `{metrics.get('max_abs_r_radps', math.nan):.3f}`",
        f"- max_abs_beta_deg: `{metrics.get('max_abs_beta_deg', math.nan):.3f}`",
        f"- max_abs_cross_track_m: `{metrics.get('max_abs_cross_track_m', math.nan):.3f}`",
        f"- max_abs_yaw_error_deg: `{metrics.get('max_abs_yaw_error_deg', math.nan):.3f}`",
        f"- rudder_saturation_ratio: `{metrics.get('rudder_saturation_ratio', math.nan):.3f}`",
        f"- final_distance_m: `{metrics.get('final_distance_m', math.nan):.3f}`",
        f"- final_cross_track_m: `{metrics.get('final_cross_track_m', math.nan):.3f}`",
        f"- final_xy_m: `({metrics.get('final_x_m', math.nan):.3f}, {metrics.get('final_y_m', math.nan):.3f})`",
        f"- final_yaw_deg: `{metrics.get('final_yaw_deg', math.nan):.3f}`",
        "",
        "## 诊断发现",
        "",
    ]
    for finding in summary["findings"]:
        lines.append(f"- `{finding['severity']}` `{finding['code']}`: {finding['message']}")

    if plot_paths:
        lines.extend(["", "## 输出图像", ""])
        for path in plot_paths:
            lines.append(f"- `{path.name}`")

    report_path = output / "diagnostic_summary.md"
    report_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return report_path


def run_diagnostics(
    history_path: str | Path,
    out_dir: str | Path,
    *,
    thresholds: DiagnosticThresholds | None = None,
    plots: bool = True,
) -> dict[str, Any]:
    """读取 history，生成诊断摘要，可选生成图像。"""

    history = load_history(history_path)
    summary = summarize_history(history, thresholds)
    plot_paths = generate_plots(history, out_dir) if plots and history else []
    report_path = write_report(summary, plot_paths, out_dir)
    return {**summary, "report_path": str(report_path), "plot_paths": [str(path) for path in plot_paths]}


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="读取 ASV history 并生成发散/控制饱和诊断报告")
    parser.add_argument("--history", type=str, default="simulation_history.jsonl", help="JSON Lines history 路径")
    parser.add_argument("--out", type=str, default="diagnostics", help="诊断输出目录")
    parser.add_argument("--no-plots", action="store_true", help="只生成 Markdown 摘要，不生成 PNG 图")
    parser.add_argument("--max-u", type=float, default=5.0, help="u 速度报警阈值，单位 m/s")
    parser.add_argument("--max-v", type=float, default=3.0, help="v 速度报警阈值，单位 m/s")
    parser.add_argument("--max-r", type=float, default=2.0, help="r 艏摇角速度报警阈值，单位 rad/s")
    parser.add_argument("--max-beta", type=float, default=45.0, help="漂角报警阈值，单位 deg")
    parser.add_argument("--max-cross-track", type=float, default=8.0, help="横向误差报警阈值，单位 m")
    parser.add_argument("--final-distance", type=float, default=5.0, help="末端距目标报警阈值，单位 m")
    return parser


def main(argv: Iterable[str] | None = None) -> None:
    parser = build_arg_parser()
    args = parser.parse_args(list(argv) if argv is not None else None)
    thresholds = DiagnosticThresholds(
        max_abs_u_mps=args.max_u,
        max_abs_v_mps=args.max_v,
        max_abs_r_radps=args.max_r,
        max_abs_beta_deg=args.max_beta,
        final_distance_warn_m=args.final_distance,
        cross_track_warn_m=args.max_cross_track,
    )
    result = run_diagnostics(args.history, args.out, thresholds=thresholds, plots=not args.no_plots)
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
