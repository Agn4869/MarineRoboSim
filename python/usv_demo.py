"""MarineRoboSim teaching hull for Fossen's Python Vehicle Simulator (PVS)."""
from pathlib import Path

import numpy as np


class USVDemo:
    """Planar example with synthetic coefficients. No calibrated vessel data."""

    name = "MarineRoboSim Demo"
    L = 2.75
    controlMode = "stepInput"
    controlDescription = "Turn, disturbance pulse and bucket deployment"
    controls = ["Rudder (%)", "Throttle (%)", "Bucket (%)", "Disturbance (%)"]
    dimU = len(controls)

    def __init__(self):
        self.nu = np.zeros(6)
        self.u_actual = np.zeros(self.dimU)

    def stepInput(self, t):
        """Same maneuver as simulink/run_demo.m."""
        return np.array([32. if 9 <= t < 26 else 0., 57.,
                         68. if 44 <= t < 50 else 0., -37. if 30 <= t < 35 else 0.])

    @staticmethod
    def acceleration(nu, command):
        """Return surge, sway and yaw derivatives in FRD, using SI units."""
        u, v, r = nu[0], nu[1], nu[5]
        rudder, throttle, bucket, pulse = command
        delta = np.deg2rad(23. * rudder / 100.)
        rpm = np.interp(throttle, [0, 25, 65, 100], [0, 355, 790, 1360])
        z, q = rpm / 1360., bucket / 100.
        turn = np.sin(delta)
        thrust = .86*z*(1 - .71*q - .48*q*q - .24*q**3)
        du = (-.19*u*abs(u) + .043*v*v + .071*v*r - .082*r*r
              - .095*u*u*turn*turn + thrust - .31*q*u)
        dv = (-.73*v - .39*v*abs(v) - .17*r + .14*r*abs(r)
              - .063*v*r - .46*u*r + .22*u*u*turn)
        target = z*(.81*delta - .27*delta**3 + .36*delta*z)
        dr = .67*(target-r) + .0175*pulse/100.
        return np.array([du, dv, dr])

    def dynamics(self, eta, nu, u_actual, u_control, sampleTime):
        """PVS updates velocity here and integrates pose in attitudeEuler."""
        dt = float(sampleTime)
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("sampleTime must be positive and finite")
        velocity = np.array(nu, dtype=float, copy=True)
        command = np.asarray(u_control, dtype=float)
        if velocity.shape != (6,) or command.shape != (4,):
            raise ValueError("Expected nu[6] and four input percentages")
        if not (np.isfinite(velocity).all() and np.isfinite(command).all()):
            raise ValueError("Expected finite velocities and inputs")
        actual = np.clip(command, [-100, 0, 0, -100], 100)
        velocity[[0, 1, 5]] += dt * self.acceleration(velocity, actual)
        return velocity, actual


def main():
    import sys
    from matplotlib import pyplot as plt

    root = Path(__file__).resolve().parents[1]
    source = root.parent / "PythonVehicleSimulator" / "src"
    if source.is_dir():
        sys.path.insert(0, str(source))
    from python_vehicle_simulator.lib import simulate

    time, data = simulate(1200, .05, USVDemo())
    t = time.ravel()
    output = root / "demo_output"
    output.mkdir(exist_ok=True)
    np.savetxt(output / "pvs.csv", np.column_stack((t, data[:, [0, 1, 5, 6, 7, 11]])),
               delimiter=",", header="t,north,east,yaw,u,v,r", comments="")
    fig, (track, rates) = plt.subplots(1, 2, figsize=(10, 4), layout="constrained")
    track.plot(data[:, 1], data[:, 0], color="#087f83")
    track.scatter(data[[0, -1], 1], data[[0, -1], 0], c=["#0866cb", "#db7026"])
    track.set(xlabel="East (m)", ylabel="North (m)", aspect="equal", title="PVS / NED track")
    rates.plot(t, np.rad2deg(data[:, 11]), color="#0866cb")
    rates.set(xlabel="Time (s)", ylabel="Yaw rate (deg/s)", title="Yaw response")
    rates.margins(y=.20)
    for a, b, label in [(9, 26, "Rudder"), (30, 35, "Disturbance"), (44, 50, "Bucket")]:
        rates.axvspan(a, b, color="#087f83", alpha=.08)
        rates.text((a+b)/2, .94, label, ha="center", va="top",
                   transform=rates.get_xaxis_transform(), fontsize=9)
    for ax in (track, rates):
        ax.grid(alpha=.2)
    fig.savefig(output / "pvs.png", dpi=140)
    print(output / "pvs.png")


if __name__ == "__main__":
    main()
