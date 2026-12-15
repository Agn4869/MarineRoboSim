# Adapted for MarineRoboSim in Python. See README.md for upstream sources and license.
"""船舶三自由度运动模型。

本文件参考 PythonVehicleSimulator 的组织方式：模型只负责动力学导数、
船型参数和便于查找的示例 autopilot 参数，
不直接关心路径、控制器或通信。默认实现为参考路径跟踪项目中的
三自由度面内水面船模型，并保留 ASV-mini 中辨识得到的 rpm/翻斗模型
作为本地联调选项，便于后续做模型替换或参数辨识。
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math

import numpy as np


@dataclass
class VesselState:
    """无人船状态。

    坐标约定：x 为 East，y 为 North，yaw 为从 x 轴逆时针为正的弧度角。
    速度 ``u/v/r`` 分别是艇体系纵荡、横荡和艏摇角速度。
    """

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    u: float = 0.0
    v: float = 0.0
    r: float = 0.0

    def to_dict(self) -> dict[str, float]:
        """转为可 JSON 序列化的字典。"""

        return asdict(self)


@dataclass(frozen=True)
class ControlInput:
    """船舶控制输入。

    Attributes:
        rudder_rad: 舵角，单位 rad。
        rpm: 推进器转速指令。ASV-mini 的辨识模型使用此量的平方项。
        bucket: 翻斗/倒车斗开度，保留 ASV-mini 本地脚本中的输入维度。
    """

    rudder_rad: float = 0.0
    rpm: float = 0.0
    bucket: float = 0.0
    thrust_n: float = 3.86
    yaw_disturbance_nm: float = 0.0

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


@dataclass(frozen=True)
class HeadingAutopilotProfile:
    """船型自带的示例艏向 autopilot 参数。

    PVS 的船模常把一个 headingAutopilot 示例放在船类里。这里保留同样的
    查找便利性，但不把控制律硬塞进动力学：船模只保存参数和工厂方法，
    真正的 PID 计算仍由 ``control.py`` 完成。
    """

    name: str
    kp: float = 1.0
    ki: float = 0.0
    kd: float = 1.5
    derivative_filter_n: float = 10.0
    output_min_deg: float = -20.0
    output_max_deg: float = 20.0
    target_speed_mps: float = 1.2
    base_rpm: float = 4.0
    kp_rpm: float = 4.0
    rpm_min: float = 0.0
    rpm_max: float = 25.0
    bucket: float = 0.0
    thrust_n: float = 3.86

    def create_controller(self):
        """根据本船型默认参数创建一个基础艏向控制器。"""

        from .control import HeadingPID, PIDConfig, PathFollowingController, SpeedConfig, SpeedToRpmController

        pid = HeadingPID(
            PIDConfig(
                kp=self.kp,
                ki=self.ki,
                kd=self.kd,
                derivative_filter_n=self.derivative_filter_n,
                output_min_deg=self.output_min_deg,
                output_max_deg=self.output_max_deg,
            )
        )
        speed = SpeedToRpmController(
            SpeedConfig(
                target_speed_mps=self.target_speed_mps,
                base_rpm=self.base_rpm,
                kp_rpm=self.kp_rpm,
                rpm_min=self.rpm_min,
                rpm_max=self.rpm_max,
                bucket=self.bucket,
                thrust_n=self.thrust_n,
            )
        )
        return PathFollowingController(pid, speed)


@dataclass(frozen=True)
class MiniASVCoefficients:
    """ASV-mini 多项式模型参数。

    与公开的 MarineRoboLab MiniASV 三自由度示例对齐。
    """

    a_11: float = -0.0063
    a_12: float = -0.0452
    a_13: float = -0.3501
    a_14: float = 6.3234e-4
    a_21: float = -0.0452
    a_22: float = -0.0221
    a_23: float = -0.3722
    a_24: float = 1.5492
    a_25: float = 3.9057e-4
    a_31: float = 0.1497
    a_32: float = -9.6419
    a_33: float = -0.0052
    a_34: float = 0.0278
    a_35: float = 2.6258e-4


class MiniASVModel:
    """ASV-mini 三自由度动力学模型。

    模型输入和 MATLAB 版本保持一致：``[u, v, r, rudder, rpm, bucket]``。
    状态推进由 ``integrators.py`` 中的积分器完成。
    """

    def __init__(self, coefficients: MiniASVCoefficients | None = None) -> None:
        self.coefficients = coefficients or MiniASVCoefficients()
        self.heading_autopilot = HeadingAutopilotProfile(
            name="asv-mini-example-heading-autopilot",
            target_speed_mps=1.2,
            base_rpm=4.0,
            kp_rpm=4.0,
            rpm_min=0.0,
            rpm_max=25.0,
            bucket=0.0,
            thrust_n=3.86,
        )

    def create_heading_autopilot(self):
        """创建 ASV-mini 的基础示例艏向 autopilot。"""

        return self.heading_autopilot.create_controller()

    def velocity_derivative(
        self,
        state: VesselState,
        control: ControlInput,
    ) -> tuple[float, float, float]:
        """计算 ``u_dot, v_dot, r_dot``。"""

        c = self.coefficients
        u, v, r = state.u, state.v, state.r
        rudder = control.rudder_rad
        rpm = control.rpm
        bucket = control.bucket

        # 纵向加速度由阻尼、艏摇耦合和推进器推力共同决定。
        dot_u_model = (
            c.a_11 * u * u
            + c.a_12 * v * v
            + c.a_13 * r * r
            + c.a_14 * rpm * rpm * math.cos(rudder)
        )
        # ASV-mini 中额外扣除了 rpm/bucket 的二次经验项，保留用于翻斗调试。
        dot_u_bucket = (
            5.8591e-8 * rpm * rpm
            - 1.769e-6 * rpm * bucket
            + 2.4033e-6 * bucket * bucket
        )
        dot_u = dot_u_model - dot_u_bucket

        dot_v = (
            c.a_21 * v
            + c.a_22 * v * abs(v)
            + c.a_23 * r
            + c.a_24 * r * abs(r)
            + c.a_25 * rpm * rpm * math.sin(rudder)
        )
        dot_r = (
            c.a_31 * r
            + c.a_32 * r * abs(r)
            + c.a_33 * v
            + c.a_34 * v * abs(v)
            + c.a_35 * rpm * rpm * math.sin(rudder)
        )
        return dot_u, dot_v, dot_r


@dataclass(frozen=True)
class Surface3DOFCoefficients:
    """参考 ASV-Path-Following-Simulation 的三自由度水面船模型参数。

    原参考项目文件名为 ``AuvMathModel.m``，但在本项目中仅使用水平面
    ``surge/sway/yaw`` 三自由度来描述 ASV 的水面运动。
    """

    m: float = 30.51
    izz: float = 3.45
    xg: float = 0.0
    x_dot_u: float = -0.93
    x_uu: float = -1.62
    x_vr: float = 35.5
    x_rr: float = -1.93
    y_dot_v: float = -35.5
    y_dot_r: float = 1.93
    y_vv: float = -131.0
    y_rr: float = 0.632
    y_ur: float = 5.22
    y_uv: float = -28.6
    y_uu_delta: float = -9.64
    n_dot_v: float = 1.93
    n_dot_r: float = -4.88
    n_vv: float = -3.18
    n_rr: float = -9.4
    n_ur: float = -2.0
    n_uv: float = -2.4
    n_uu_delta: float = 6.15


class Surface3DOFModel:
    """参考 ASV-Path-Following-Simulation 的 ASV 面内三自由度模型。

    该模型使用纵向推力 ``Xprop`` 和舵角 ``delta``，与参考项目中的
    ``AuvMathModel.m`` 对齐。虽然原文件名含 AUV，但此处只保留水面船
    路径跟踪需要的 ``u/v/r``，适合作为默认 ASV 仿真对象；
    ASV-mini rpm/翻斗模型仍保留在 ``MiniASVModel`` 中用于本地协议联调。
    """

    def __init__(self, coefficients: Surface3DOFCoefficients | None = None) -> None:
        self.coefficients = coefficients or Surface3DOFCoefficients()
        self.heading_autopilot = HeadingAutopilotProfile(
            name="surface-3dof-strict-heading-autopilot",
            kp=1.0,
            ki=0.0,
            kd=1.5,
            derivative_filter_n=10.0,
            output_min_deg=-20.0,
            output_max_deg=20.0,
            target_speed_mps=1.2,
            thrust_n=3.86,
        )
        c = self.coefficients
        self.mass_matrix = np.array(
            [
                [c.m - c.x_dot_u, 0.0, 0.0],
                [0.0, c.m - c.y_dot_v, c.m * c.xg - c.y_dot_r],
                [0.0, c.m * c.xg - c.n_dot_v, c.izz - c.n_dot_r],
            ],
            dtype=float,
        )
        self.mass_inverse = np.linalg.inv(self.mass_matrix)

    def create_heading_autopilot(self):
        """创建三自由度水面船的基础示例艏向 autopilot。"""

        return self.heading_autopilot.create_controller()

    def velocity_derivative(
        self,
        state: VesselState,
        control: ControlInput,
    ) -> tuple[float, float, float]:
        c = self.coefficients
        u, v, r = state.u, state.v, state.r
        delta = control.rudder_rad
        x_sum = (
            c.x_uu * u * abs(u)
            + (c.x_vr + c.m) * v * r
            + (c.x_rr + c.m * c.xg) * r * r
            + control.thrust_n
        )
        y_sum = (
            c.y_vv * v * abs(v)
            + c.y_rr * r * abs(r)
            + (c.y_ur - c.m) * u * r
            + c.y_uv * u * v
            + c.y_uu_delta * u * u * delta
        )
        n_sum = (
            control.yaw_disturbance_nm
            + c.n_vv * v * abs(v)
            + c.n_rr * r * abs(r)
            + (c.n_ur - c.m * c.xg) * u * r
            + c.n_uv * u * v
            + c.n_uu_delta * u * u * delta
        )
        dot = self.mass_inverse @ np.array([x_sum, y_sum, n_sum], dtype=float)
        return float(dot[0]), float(dot[1]), float(dot[2])
