"""Run the built-in ASV course or replay a local trajectory."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

COLUMNS = "time_s,x_m,y_m,surge_m_s,sway_m_s,yaw_rate_rad_s,rudder_rad"
OUTPUT = Path(__file__).resolve().parents[1] / "demo_output"


def read_track(path):
    with path.open(encoding="utf8") as stream:
        if stream.readline().strip() != COLUMNS:
            raise ValueError(f"Expected header {COLUMNS}")
        rows = np.loadtxt(stream, delimiter=",", ndmin=2, comments=None)
    if rows.shape[1] != 7 or len(rows) < 2 or not np.isfinite(rows).all():
        raise ValueError("Expected at least two complete finite samples")
    if np.any(np.diff(rows[:, 0]) <= 0):
        raise ValueError("Time must increase strictly")
    return rows


def simulate(mini=False, lab=None):
    from asv.simulation import ASVSimulation, SimulationConfig

    config = SimulationConfig(duration_s=260.)
    if mini:
        config = SimulationConfig(duration_s=60., model_type="mini", sim_profile="engineering",
                                  initial_u_mps=0., current_speed_mps=0., current_direction_deg=0.)
    config.mqtt.dry_run = True
    OUTPUT.mkdir(exist_ok=True)
    log = OUTPUT / ("mini.jsonl" if mini else "surface.jsonl")
    history = ASVSimulation(config).run(history_path=log)
    if lab:
        subprocess.run([sys.executable, str(Path(__file__).with_name("check_mini.py")),
                        str(lab), str(log)], check=True)
    rows = np.array([[sample["sim_time_s"],
                      *(sample["state"][k] for k in ("x", "y", "u", "v", "r")),
                      sample["control"]["rudder_rad"]] for sample in history])
    if not np.isfinite(rows).all():
        raise ValueError("Simulation produced non-finite states")
    print(f'{rows[-1, 0]:.1f} s, finished={history[-1]["finished"]}, history={log}')
    return rows, [config.start, *config.waypoints]


def render(rows, route=None):
    from matplotlib.figure import Figure

    t, x, y, u, v, rate, rudder = rows.T
    fig = Figure(figsize=(10, 4), layout="constrained")
    grid = fig.add_gridspec(2, 2)
    track = fig.add_subplot(grid[:, 0])
    if route:
        track.plot(*zip(*route), "--o", markersize=3, color="#94a3b8", label="Route")
    track.plot(x, y, color="#006cc4")
    track.scatter(x[0], y[0], color="#129b82", label="Start", zorder=3)
    track.scatter(x[-1], y[-1], color="#e28615", label="Last sample", zorder=3)
    track.set(xlabel="Local x (m)", ylabel="Local y (m)", aspect="equal")
    speed = fig.add_subplot(grid[0, 1])
    speed.plot(t, u, label="Surge")
    speed.plot(t, v, label="Sway")
    speed.set_ylabel("Velocity (m/s)")
    for axis in (speed, track):
        axis.legend(frameon=False)
    yaw = fig.add_subplot(grid[1, 1])
    yaw.plot(t, rate, color="#006cc4")
    yaw.set(xlabel="Time (s)", ylabel="Yaw rate (rad/s)")
    control = yaw.twinx()
    control.plot(t, rudder, color="#129b82", linestyle="--")
    control.set_ylabel("Rudder (rad)", color="#129b82")
    OUTPUT.mkdir(exist_ok=True)
    fig.savefig(OUTPUT / "asv.png", dpi=160)
    np.savetxt(OUTPUT / "asv.csv", rows, delimiter=",", header=COLUMNS, comments="")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    inputs = parser.add_mutually_exclusive_group()
    inputs.add_argument("--mini", action="store_true", help="60 s engineering MiniASV demo")
    inputs.add_argument("--source", type=Path, help="Trusted directory with examples/export_asv.py")
    inputs.add_argument("--csv", type=Path)
    parser.add_argument("--lab", type=Path, help="Optional local MarineRoboLab for adapter checks")
    args = parser.parse_args()
    route = None
    if args.csv:
        if args.lab:
            parser.error("--lab requires --mini or --source")
        rows = read_track(args.csv)
    elif args.source:
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "track.csv"
            cmd = [sys.executable, "examples/export_asv.py", str(output)]
            if args.lab:
                cmd.extend(["--lab", str(args.lab.resolve())])
            subprocess.run(cmd, cwd=args.source, check=True)
            rows = read_track(output)
    else:
        if args.lab and not args.mini:
            parser.error("--lab requires --mini or --source")
        rows, route = simulate(args.mini, args.lab)
    render(rows, route)
    print(len(rows), "samples written to", OUTPUT)


if __name__ == "__main__":
    main()
