"""Run a trusted local ASV adapter or inspect an existing offline trajectory."""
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


def render(rows):
    from matplotlib.figure import Figure

    t, x, y, u, v, rate, rudder = rows.T
    fig = Figure(figsize=(10, 4), layout="constrained")
    grid = fig.add_gridspec(2, 2)
    track = fig.add_subplot(grid[:, 0])
    track.plot(x, y, color="#006cc4")
    track.scatter(x[0], y[0], color="#129b82", label="Start", zorder=3)
    track.scatter(x[-1], y[-1], color="#e28615", label="Finish", zorder=3)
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
    inputs = parser.add_mutually_exclusive_group(required=True)
    inputs.add_argument("--source", type=Path, help="Trusted directory with examples/export_asv.py")
    inputs.add_argument("--csv", type=Path)
    parser.add_argument("--lab", type=Path, help="Optional local MarineRoboLab for adapter checks")
    args = parser.parse_args()
    if args.csv:
        if args.lab:
            parser.error("--lab requires --source")
        rows = read_track(args.csv)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "track.csv"
            cmd = [sys.executable, "examples/export_asv.py", str(output)]
            if args.lab:
                cmd.extend(["--lab", str(args.lab.resolve())])
            subprocess.run(cmd, cwd=args.source, check=True)
            rows = read_track(output)
    render(rows)
    print(len(rows), "samples written to", OUTPUT)


if __name__ == "__main__":
    main()
