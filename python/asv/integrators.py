# Adapted for MarineRoboSim in Python. See README.md for upstream sources and license.
"""ASV 固定步长积分策略。

本模块把“动力学导数如何推进成下一时刻状态”从船舶模型和仿真主循环中
拆出来。这样 `models.py` 更接近 PythonVehicleSimulator 的组织习惯：
船型提供参数和 ``velocity_derivative()``，积分器决定欧拉积分、海流叠加
以及 strict-simulink 复刻所需的信号顺序。
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Protocol

from .angles import wrap_degrees_360, wrap_radians_pi
from .environment import (
    EnvironmentState,
    FlowConfig,
    body_flow_components,
    course_and_beta,
)
from .models import ControlInput, VesselState


class VesselDynamicsModel(Protocol):
    """积分器需要的最小船模接口。"""

    def velocity_derivative(
        self,
        state: VesselState,
        control: ControlInput,
    ) -> tuple[float, float, float]:
        """返回船体系相对速度导数 ``u_dot, v_dot, r_dot``。"""


@dataclass(frozen=True)
class IntegrationResult:
    """单步积分结果。"""

    state: VesselState
    environment: EnvironmentState


class EngineeringEulerIntegrator:
    """工程模式欧拉积分器。

    该策略先用船模动力学更新 ``u/v/r``，再按当前艏向把船体系速度投到
    ENU，并在世界坐标中直接叠加 ``current_east/current_north``。它更
    适合工程联调和 ASV-mini rpm/翻斗模型，不强求与 Simulink 每根信号线
    完全一致。
    """

    def __init__(self, model: VesselDynamicsModel) -> None:
        self.model = model

    def step(
        self,
        state: VesselState,
        control: ControlInput,
        dt: float,
        *,
        current_east: float = 0.0,
        current_north: float = 0.0,
    ) -> IntegrationResult:
        dot_u, dot_v, dot_r = self.model.velocity_derivative(state, control)
        next_u = state.u + dt * dot_u
        next_v = state.v + dt * dot_v
        next_r = state.r + dt * dot_r

        cos_yaw = math.cos(state.yaw)
        sin_yaw = math.sin(state.yaw)
        x_dot = next_u * cos_yaw - next_v * sin_yaw + current_east
        y_dot = next_u * sin_yaw + next_v * cos_yaw + current_north
        next_state = VesselState(
            x=state.x + dt * x_dot,
            y=state.y + dt * y_dot,
            yaw=wrap_radians_pi(state.yaw + dt * next_r),
            u=next_u,
            v=next_v,
            r=next_r,
        )

        # 工程模式历史输出沿用旧实现：状态积分用步初艏向，环境快照用步末艏向。
        env_cos_yaw = math.cos(next_state.yaw)
        env_sin_yaw = math.sin(next_state.yaw)
        env_x_dot = next_u * env_cos_yaw - next_v * env_sin_yaw + current_east
        env_y_dot = next_u * env_sin_yaw + next_v * env_cos_yaw + current_north
        true_course_deg, beta_deg = course_and_beta(next_u, next_v, env_x_dot, env_y_dot)
        environment = EnvironmentState(
            flow_u_mps=current_east,
            flow_v_mps=current_north,
            absolute_u_mps=next_u,
            absolute_v_mps=next_v,
            x_dot_mps=env_x_dot,
            y_dot_mps=env_y_dot,
            true_course_deg=true_course_deg,
            beta_deg=beta_deg,
            compass_yaw_deg=wrap_degrees_360(math.degrees(next_state.yaw)),
            compass_noise_deg=0.0,
            compass_bias_deg=0.0,
        )
        return IntegrationResult(next_state, environment)


class StrictSimulinkIntegrator:
    """strict-simulink 欧拉积分器。

    这里保留参考 Simulink 的关键顺序：位置积分使用当前时刻由水流、相对
    速度和艏向得到的 ``xdot/ydot``；同时用动力学更新下一时刻的
    ``u_r/v_r/r/yaw``，再计算下一时刻环境输出，供日志和遥测使用。
    """

    def __init__(self, model: VesselDynamicsModel, flow: FlowConfig) -> None:
        self.model = model
        self.flow = flow

    def step(
        self,
        state: VesselState,
        control: ControlInput,
        dt: float,
        *,
        env_before: EnvironmentState,
    ) -> IntegrationResult:
        dot_u, dot_v, dot_r = self.model.velocity_derivative(state, control)
        next_u = state.u + dt * dot_u
        next_v = state.v + dt * dot_v
        next_r = state.r + dt * dot_r
        next_yaw = (state.yaw + dt * next_r) % (2.0 * math.pi)

        # strict 模式的位置积分复用当前时刻 Simulink 信号线上的 xdot/ydot。
        next_x = state.x + dt * env_before.x_dot_mps
        next_y = state.y + dt * env_before.y_dot_mps
        next_state = VesselState(x=next_x, y=next_y, yaw=next_yaw, u=next_u, v=next_v, r=next_r)

        flow_u, flow_v = body_flow_components(self.flow, next_yaw)
        u_abs = next_u + flow_u
        v_abs = next_v + flow_v
        cos_yaw = math.cos(next_yaw)
        sin_yaw = math.sin(next_yaw)
        x_dot = u_abs * cos_yaw - v_abs * sin_yaw
        y_dot = u_abs * sin_yaw + v_abs * cos_yaw
        true_course_deg, beta_deg = course_and_beta(u_abs, v_abs, x_dot, y_dot)
        environment = EnvironmentState(
            flow_u_mps=flow_u,
            flow_v_mps=flow_v,
            absolute_u_mps=u_abs,
            absolute_v_mps=v_abs,
            x_dot_mps=x_dot,
            y_dot_mps=y_dot,
            true_course_deg=true_course_deg,
            beta_deg=beta_deg,
            compass_yaw_deg=env_before.compass_yaw_deg,
            compass_noise_deg=env_before.compass_noise_deg,
            compass_bias_deg=env_before.compass_bias_deg,
        )
        return IntegrationResult(next_state, environment)
