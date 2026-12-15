# Adapted for MarineRoboSim in Python. See README.md for upstream sources and license.
"""环境干扰与罗盘传感器。

strict-simulink 模式按参考 Simulink 模型实现三类环境/测量项：
1. 常值水流：在船体系中计算 flowu/flowv，再叠加到相对速度 u_r/v_r。
2. 航迹/漂角输出：由绝对速度计算 true_course_deg 和 beta_deg。
3. 罗盘测量：10 s 采样的随机噪声、一阶滤波和固定偏置。
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
import random

from .angles import wrap_degrees_360


@dataclass
class FlowConfig:
    """常值水流参数。"""

    direction_deg: float = 45.0
    velocity_mps: float = 0.2


@dataclass
class CompassNoiseConfig:
    """参考罗盘噪声参数。

    Simulink 中 Random Number 方差为 0.2，采样时间为 10 s；噪声通过
    ``noise_dot = sample - 0.6 * noise`` 一阶系统，再加固定 bias。
    """

    variance: float = 0.2
    sample_time_s: float = 10.0
    damping: float = 0.6
    seed: int | None = 1
    bias_seed: int | None = 2
    bias_deg: float | None = None


@dataclass
class EnvironmentState:
    """当前环境与测量输出。"""

    flow_u_mps: float
    flow_v_mps: float
    absolute_u_mps: float
    absolute_v_mps: float
    x_dot_mps: float
    y_dot_mps: float
    true_course_deg: float
    beta_deg: float
    compass_yaw_deg: float
    compass_noise_deg: float
    compass_bias_deg: float

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


def normalize_flow_angle(angle_rad: float) -> float:
    """复刻参考 MATLAB Function 对 dAngle 的单圈归一化。"""

    two_pi = 2.0 * math.pi
    if angle_rad > two_pi:
        return angle_rad - two_pi
    if angle_rad < 0.0:
        return angle_rad + two_pi
    return angle_rad


def body_flow_components(config: FlowConfig, yaw_rad: float) -> tuple[float, float]:
    """把世界水流方向转换为船体系 ``flowu/flowv``。"""

    d_angle = normalize_flow_angle(math.radians(config.direction_deg) - yaw_rad)
    return (
        config.velocity_mps * math.cos(d_angle),
        config.velocity_mps * math.sin(d_angle),
    )


def course_and_beta(u_abs: float, v_abs: float, x_dot: float, y_dot: float) -> tuple[float, float]:
    """计算航迹角和漂角，单位 deg。"""

    true_course_deg = wrap_degrees_360(math.degrees(math.atan2(y_dot, x_dot)))
    if abs(u_abs) < 1e-9:
        beta_rad = math.copysign(math.pi / 2.0, v_abs)
    else:
        beta_rad = math.atan(v_abs / u_abs)
    return true_course_deg, math.degrees(beta_rad)


class CompassSensor:
    """带噪声和偏置的罗盘模型。"""

    def __init__(self, config: CompassNoiseConfig | None = None) -> None:
        self.config = config or CompassNoiseConfig()
        self._rng = random.Random(self.config.seed)
        self._bias_rng = random.Random(self.config.bias_seed)
        self.noise_deg = 0.0
        self.current_sample = 0.0
        self.next_sample_time_s = 0.0
        self.bias_deg = (
            float(self.config.bias_deg)
            if self.config.bias_deg is not None
            else float(round(self._bias_rng.random() * 20.0 - 10.0))
        )

    def reset(self) -> None:
        self._rng = random.Random(self.config.seed)
        self._bias_rng = random.Random(self.config.bias_seed)
        self.noise_deg = 0.0
        self.current_sample = 0.0
        self.next_sample_time_s = 0.0
        self.bias_deg = (
            float(self.config.bias_deg)
            if self.config.bias_deg is not None
            else float(round(self._bias_rng.random() * 20.0 - 10.0))
        )

    def measure(self, true_yaw_deg: float, sim_time_s: float, dt: float) -> float:
        """返回带噪声的罗盘艏向。"""

        if sim_time_s + 1e-12 >= self.next_sample_time_s:
            std = math.sqrt(max(self.config.variance, 0.0))
            self.current_sample = self._rng.gauss(0.0, std)
            self.next_sample_time_s += self.config.sample_time_s

        noise_dot = self.current_sample - self.config.damping * self.noise_deg
        self.noise_deg += dt * noise_dot
        return wrap_degrees_360(true_yaw_deg + self.noise_deg + self.bias_deg)


def strict_environment_state(
    flow: FlowConfig,
    compass: CompassSensor,
    *,
    yaw_rad: float,
    yaw_deg: float,
    u_relative: float,
    v_relative: float,
    sim_time_s: float,
    dt: float,
) -> EnvironmentState:
    """计算 strict-simulink 模式下的环境、运动学和罗盘输出。"""

    flow_u, flow_v = body_flow_components(flow, yaw_rad)
    u_abs = u_relative + flow_u
    v_abs = v_relative + flow_v
    cos_yaw = math.cos(yaw_rad)
    sin_yaw = math.sin(yaw_rad)
    x_dot = u_abs * cos_yaw - v_abs * sin_yaw
    y_dot = u_abs * sin_yaw + v_abs * cos_yaw
    true_course_deg, beta_deg = course_and_beta(u_abs, v_abs, x_dot, y_dot)
    compass_yaw_deg = compass.measure(yaw_deg, sim_time_s, dt)
    return EnvironmentState(
        flow_u_mps=flow_u,
        flow_v_mps=flow_v,
        absolute_u_mps=u_abs,
        absolute_v_mps=v_abs,
        x_dot_mps=x_dot,
        y_dot_mps=y_dot,
        true_course_deg=true_course_deg,
        beta_deg=beta_deg,
        compass_yaw_deg=compass_yaw_deg,
        compass_noise_deg=compass.noise_deg,
        compass_bias_deg=compass.bias_deg,
    )
