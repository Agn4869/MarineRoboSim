# Adapted for MarineRoboSim in Python. See README.md for upstream sources and license.
"""路径管理与 LOS/ALOS 导引。

ASV-Path-Following-Simulation 的分层方式是：
航点切换 -> 路径坐标误差 -> LOS/ALOS 期望艏向 -> PID 艏向控制。
这里把每一层拆成独立类，便于测试和替换。
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
import math
from typing import Iterable, Sequence

from .angles import wrap_radians_pi


Point = tuple[float, float]


@dataclass
class PathError:
    """船舶相对当前路径段的误差。"""

    segment_index: int
    target: Point
    path_angle_rad: float
    along_track_m: float
    cross_track_m: float
    distance_to_target_m: float
    is_finished: bool = False
    waypoint_id: int = 1

    def to_dict(self) -> dict[str, float | int | bool | Point]:
        return asdict(self)


class WaypointManager:
    """航点切换器。

    ``waypoints`` 不包含起点；起点由 ``start`` 单独给出。切换条件同时考虑
    沿程误差和目标点距离，避免高速或大步长时错过航点。
    """

    def __init__(
        self,
        waypoints: Iterable[Sequence[float]],
        start: Sequence[float] = (0.0, 0.0),
        switch_radius_m: float = 2.0,
    ) -> None:
        self.start: Point = (float(start[0]), float(start[1]))
        self.waypoints: list[Point] = [(float(p[0]), float(p[1])) for p in waypoints]
        if not self.waypoints:
            raise ValueError("至少需要一个航点。")
        self.switch_radius_m = switch_radius_m
        self.segment_index = 0

    @property
    def finished(self) -> bool:
        return self.segment_index >= len(self.waypoints)

    def reset(self) -> None:
        self.segment_index = 0

    def _segment(self) -> tuple[Point, Point]:
        if self.finished:
            last = self.waypoints[-1]
            return last, last
        start = self.start if self.segment_index == 0 else self.waypoints[self.segment_index - 1]
        target = self.waypoints[self.segment_index]
        return start, target

    def update(self, position: Sequence[float]) -> PathError:
        """根据当前位置更新航点编号并返回路径误差。"""

        if self.finished:
            last = self.waypoints[-1]
            return PathError(
                segment_index=len(self.waypoints) - 1,
                target=last,
                path_angle_rad=0.0,
                along_track_m=0.0,
                cross_track_m=0.0,
                distance_to_target_m=math.hypot(position[0] - last[0], position[1] - last[1]),
                is_finished=True,
            )

        error = self._calculate_error(position)
        while self._should_advance(error) and self.segment_index < len(self.waypoints) - 1:
            self.segment_index += 1
            error = self._calculate_error(position)

        if self._should_advance(error) and self.segment_index == len(self.waypoints) - 1:
            self.segment_index += 1
            error.is_finished = True
        return error

    def _calculate_error(self, position: Sequence[float]) -> PathError:
        seg_start, target = self._segment()
        dx_path = target[0] - seg_start[0]
        dy_path = target[1] - seg_start[1]
        path_length = max(math.hypot(dx_path, dy_path), 1e-9)
        gamma = math.atan2(dy_path, dx_path)

        dx = target[0] - position[0]
        dy = target[1] - position[1]
        # 与 Simulink 中 Track Error Cal 一致：先把当前位置投影到路径坐标系。
        along = dx * math.cos(gamma) + dy * math.sin(gamma)
        cross = -dx * math.sin(gamma) + dy * math.cos(gamma)
        return PathError(
            segment_index=self.segment_index,
            target=target,
            path_angle_rad=gamma,
            along_track_m=along,
            cross_track_m=cross,
            distance_to_target_m=math.hypot(dx, dy),
            is_finished=False,
        )

    def _should_advance(self, error: PathError) -> bool:
        seg_start, target = self._segment()
        length = math.hypot(target[0] - seg_start[0], target[1] - seg_start[1])
        reached_by_distance = error.distance_to_target_m <= self.switch_radius_m
        reached_by_projection = error.along_track_m <= self.switch_radius_m or error.along_track_m <= 0.0
        return reached_by_distance or (length > 0.0 and reached_by_projection)


class StrictSimulinkWaypointManager:
    """复刻参考 Simulink 的 Waypoint Switch。

    参考模型使用一基 WPID，初始 WPID=1；当 ``xe - 4`` 出现下降沿时
    触发 WPID 自增。WPID 达到 ``WPNum + 1`` 后停止仿真。
    """

    def __init__(
        self,
        waypoints: Iterable[Sequence[float]],
        start: Sequence[float] = (0.0, 0.0),
        switch_xe_m: float = 4.0,
    ) -> None:
        self.start: Point = (float(start[0]), float(start[1]))
        self.waypoints: list[Point] = [(float(p[0]), float(p[1])) for p in waypoints]
        if not self.waypoints:
            raise ValueError("至少需要一个航点。")
        self.switch_xe_m = switch_xe_m
        self.waypoint_id = 1
        self.previous_trigger_signal = 5.0
        self._finished = False

    @property
    def finished(self) -> bool:
        return self._finished

    def reset(self) -> None:
        self.waypoint_id = 1
        self.previous_trigger_signal = 5.0
        self._finished = False

    def update(self, position: Sequence[float]) -> PathError:
        if self._finished:
            error = self._calculate_error(position, len(self.waypoints))
            error.is_finished = True
            return error

        error = self._calculate_error(position, self.waypoint_id)
        trigger_signal = error.along_track_m - self.switch_xe_m
        falling_edge = self.previous_trigger_signal > 0.0 and trigger_signal <= 0.0
        self.previous_trigger_signal = trigger_signal

        if falling_edge:
            self.waypoint_id += 1
            if self.waypoint_id >= len(self.waypoints) + 1:
                error.is_finished = True
                self._finished = True
                return error
            error = self._calculate_error(position, self.waypoint_id)

        return error

    def _calculate_error(self, position: Sequence[float], waypoint_id: int) -> PathError:
        target = self.waypoints[waypoint_id - 1]
        start = self.start if waypoint_id == 1 else self.waypoints[waypoint_id - 2]
        gamma = math.atan2(target[1] - start[1], target[0] - start[0])
        if gamma < 0.0:
            gamma += 2.0 * math.pi
        dx = target[0] - position[0]
        dy = target[1] - position[1]
        along = dx * math.cos(gamma) + dy * math.sin(gamma)
        cross = -dx * math.sin(gamma) + dy * math.cos(gamma)
        return PathError(
            segment_index=waypoint_id - 1,
            waypoint_id=waypoint_id,
            target=target,
            path_angle_rad=gamma,
            along_track_m=along,
            cross_track_m=cross,
            distance_to_target_m=math.hypot(dx, dy),
            is_finished=False,
        )


@dataclass
class GuidanceConfig:
    """LOS/ALOS 参数。"""

    algorithm: str = "ALOS"
    lookahead_m: float = 3.0
    adaptive_gain: float = 0.04
    sideslip_limit_rad: float = math.radians(45.0)
    adaptive_gate_m: float | None = None


@dataclass
class GuidanceOutput:
    """导引层输出。"""

    desired_yaw_rad: float
    desired_yaw_deg: float
    path_error: PathError
    estimated_sideslip_rad: float
    estimated_sideslip_deg: float

    def to_dict(self) -> dict[str, object]:
        data = asdict(self)
        data["path_error"] = self.path_error.to_dict()
        return data


class LOSGuidance:
    """LOS/ALOS 导引律。

    普通 LOS 使用 ``psi_d = gamma + atan(ye / Delta)``。ALOS 在此基础上
    增加侧滑角估计 ``hat_beta``，其更新式来自参考 Simulink 模型中的
    MATLAB Function：``1.45*ye*Delta*KI/sqrt(Delta^2+(ye+Delta*hat_beta)^2)``。
    """

    def __init__(self, config: GuidanceConfig | None = None) -> None:
        self.config = config or GuidanceConfig()
        self.estimated_sideslip_rad = 0.0

    def reset(self) -> None:
        self.estimated_sideslip_rad = 0.0

    def calculate(self, error: PathError, dt: float) -> GuidanceOutput:
        delta = max(self.config.lookahead_m, 1e-6)
        ye = error.cross_track_m
        gamma = error.path_angle_rad

        if self.config.algorithm.upper() == "ALOS":
            adaptive_gain = self.config.adaptive_gain
            if self.config.adaptive_gate_m is not None and abs(ye) > self.config.adaptive_gate_m:
                adaptive_gain = 0.0
            correction_input = ye + delta * self.estimated_sideslip_rad
            beta_dot = (
                1.45
                * ye
                * delta
                * adaptive_gain
                / math.sqrt(delta * delta + correction_input * correction_input)
            )
            self.estimated_sideslip_rad = max(
                -self.config.sideslip_limit_rad,
                min(self.config.sideslip_limit_rad, self.estimated_sideslip_rad + dt * beta_dot),
            )
            los_angle = math.atan(correction_input / delta)
        else:
            los_angle = math.atan(ye / delta)

        # 当前 ye 的符号来自参考 Simulink 模型：
        # ye 为负表示船在路径左侧，需要给出负向修正；因此这里使用加号。
        desired = wrap_radians_pi(gamma + los_angle)
        return GuidanceOutput(
            desired_yaw_rad=desired,
            desired_yaw_deg=math.degrees(desired) % 360.0,
            path_error=error,
            estimated_sideslip_rad=self.estimated_sideslip_rad,
            estimated_sideslip_deg=math.degrees(self.estimated_sideslip_rad),
        )
