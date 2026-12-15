# Adapted for MarineRoboSim in Python. See README.md for upstream sources and license.
"""艏向 PID、速度控制和控制分配。

控制层只接收导引层给出的期望艏向，不关心航点和路径。输出统一为
``ControlInput``，这样动力学模型、通信发布和日志记录使用同一份控制状态。
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math

from .angles import wrap_degrees_180, wrap_degrees_360
from .models import ControlInput, VesselState


@dataclass
class PIDConfig:
    """艏向 PID 参数。

    默认值来自参考 Simulink 模型的 mask：kp=1, ki=0, kd=1.5，
    输出限幅为 [-20, 20] deg。
    """

    kp: float = 1.0
    ki: float = 0.0
    kd: float = 1.5
    derivative_filter_n: float = 10.0
    output_min_deg: float = -20.0
    output_max_deg: float = 20.0
    integral_min: float = -200.0
    integral_max: float = 200.0


@dataclass
class SpeedConfig:
    """简化速度到 rpm 的映射。

    ASV-mini 模型直接使用 rpm 的平方项。这里采用低速默认值，避免仿真
    一开始出现不现实的大加速度；如果后续有实船标定数据，只需调整本层。
    """

    target_speed_mps: float = 1.2
    base_rpm: float = 4.0
    kp_rpm: float = 4.0
    rpm_min: float = 0.0
    rpm_max: float = 25.0
    bucket: float = 0.0
    thrust_n: float = 3.86


@dataclass
class ControlState:
    """控制器在当前步的完整输出。"""

    yaw_error_deg: float
    rudder_deg: float
    rpm: float
    bucket: float
    target_speed_mps: float
    thrust_n: float

    def to_dict(self) -> dict[str, float]:
        return asdict(self)


class HeadingPID:
    """与 Simulink PID Controller 对齐的离散艏向 PID。"""

    def __init__(self, config: PIDConfig | None = None) -> None:
        self.config = config or PIDConfig()
        self.integral = 0.0
        self.previous_error_deg = 0.0
        self.filtered_derivative = 0.0
        self.initialized = False

    def reset(self) -> None:
        self.integral = 0.0
        self.previous_error_deg = 0.0
        self.filtered_derivative = 0.0
        self.initialized = False

    def update(self, desired_yaw_deg: float, measured_yaw_deg: float, dt: float) -> tuple[float, float]:
        """返回 ``(rudder_deg, yaw_error_deg)``。"""

        error = wrap_degrees_180(desired_yaw_deg - measured_yaw_deg)
        raw_derivative = 0.0 if not self.initialized else (error - self.previous_error_deg) / max(dt, 1e-9)
        self.filtered_derivative += dt * self.config.derivative_filter_n * (
            raw_derivative - self.filtered_derivative
        )
        self.integral = max(
            self.config.integral_min,
            min(self.config.integral_max, self.integral + error * dt),
        )
        raw = self.config.kp * error + self.config.ki * self.integral + self.config.kd * self.filtered_derivative
        rudder = max(self.config.output_min_deg, min(self.config.output_max_deg, raw))
        self.previous_error_deg = error
        self.initialized = True
        return rudder, error


class SpeedToRpmController:
    """把目标航速转换为 rpm 指令的轻量控制器。"""

    def __init__(self, config: SpeedConfig | None = None) -> None:
        self.config = config or SpeedConfig()

    def update(self, state: VesselState) -> float:
        speed_error = self.config.target_speed_mps - state.u
        rpm = self.config.base_rpm + self.config.kp_rpm * speed_error
        return max(self.config.rpm_min, min(self.config.rpm_max, rpm))


class PathFollowingController:
    """内层控制器门面：期望艏向 + 当前状态 -> 舵角/rpm/翻斗。"""

    def __init__(
        self,
        pid: HeadingPID | None = None,
        speed_controller: SpeedToRpmController | None = None,
    ) -> None:
        self.pid = pid or HeadingPID()
        self.speed_controller = speed_controller or SpeedToRpmController()

    def reset(self) -> None:
        self.pid.reset()

    def update(
        self,
        desired_yaw_deg: float,
        state: VesselState,
        dt: float,
        measured_yaw_deg: float | None = None,
    ) -> tuple[ControlInput, ControlState]:
        measured_yaw_deg = (
            wrap_degrees_360(math.degrees(state.yaw))
            if measured_yaw_deg is None
            else wrap_degrees_360(measured_yaw_deg)
        )
        rudder_deg, yaw_error_deg = self.pid.update(desired_yaw_deg, measured_yaw_deg, dt)
        rpm = self.speed_controller.update(state)
        speed_config = self.speed_controller.config
        control = ControlInput(
            rudder_rad=math.radians(rudder_deg),
            rpm=rpm,
            bucket=speed_config.bucket,
            thrust_n=speed_config.thrust_n,
        )
        control_state = ControlState(
            yaw_error_deg=yaw_error_deg,
            rudder_deg=rudder_deg,
            rpm=rpm,
            bucket=speed_config.bucket,
            target_speed_mps=speed_config.target_speed_mps,
            thrust_n=speed_config.thrust_n,
        )
        return control, control_state
