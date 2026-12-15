"""Offline numerical check against a local MarineRoboLab checkout."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("framework", type=Path)
    parser.add_argument("history", type=Path)
    parser.add_argument("--learn", action="store_true")
    args = parser.parse_args()
    root = args.framework.resolve()
    sys.path.insert(0, str(root / "src/simulation"))
    from simulation.dynamics.mini_asv_3dof import MiniASV3DOF, MiniASVCommand

    with args.history.open(encoding="utf8") as stream:
        records = [json.loads(line) for line in stream if line.strip()]
    if len(records) < 2 or any(
        r["sim_profile"] != "engineering" or r["model_type"] != "mini"
        or r["vessel_id"] != records[0]["vessel_id"] for r in records
    ):
        parser.error("expected a single engineering/mini trajectory")
    if not np.allclose(np.diff([r["sim_time_s"] for r in records]), .1, atol=1e-9, rtol=0):
        parser.error("expected contiguous 0.1 s samples")
    states = np.array([[r["state"][k] for k in ("u", "v", "r")] for r in records])
    # A row contains the state after the command on that row.
    commands = np.array([[r["control"][k] for k in ("rudder_rad", "rpm", "bucket")]
                         for r in records[1:]])
    if not np.isfinite(states).all() or not np.isfinite(commands).all():
        parser.error("non-finite state or command")
    model = MiniASV3DOF()
    state = states[0].copy()
    replay = []
    for command in commands:
        state = state + .1 * model.acceleration(state, MiniASVCommand(*command))
        replay.append(state)
    print("max absolute error (u, v, r)", np.abs(replay - states[1:]).max(axis=0))
    np.testing.assert_allclose(replay, states[1:], atol=1e-9, rtol=0)
    if args.learn:
        sys.path.insert(0, str(root / "examples"))
        import mini_prediction as experiment
        experiment.torch.set_num_threads(1)
        print("5-step yaw rate RMSE (rad/s)",
              experiment.evaluate(experiment.train(), states[:, 1:], commands[:, :2]))


if __name__ == "__main__":
    main()
