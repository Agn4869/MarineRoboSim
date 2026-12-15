# Adapted for MarineRoboSim in Python. See README.md for upstream sources and license.
"""ASV 路径跟踪仿真入口。

本模块提供两套运行剖面：
- strict-simulink：按参考 Simulink 工程逐块复刻水流、罗盘、航点切换、
  LOS/ALOS、PID 和固定步长运动学。
- engineering：保留当前工程化实现，便于接 ASV-mini 和后续协议扩展。
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, field
import json
import math
from pathlib import Path
import time
from typing import Any, Iterable

from .angles import wrap_degrees_360
from .communications import DDSConfig, TelemetryConfig, TelemetryPublisher, UDPConfig, build_telemetry_publisher
from .control import HeadingPID, PIDConfig, PathFollowingController, SpeedConfig, SpeedToRpmController
from .environment import (
    CompassNoiseConfig,
    CompassSensor,
    EnvironmentState,
    FlowConfig,
    strict_environment_state,
)
from .guidance import GuidanceConfig, LOSGuidance, StrictSimulinkWaypointManager, WaypointManager
from .integrators import EngineeringEulerIntegrator, StrictSimulinkIntegrator
from .models import ControlInput, MiniASVModel, Surface3DOFModel, VesselState
from .mqtt import MQTTConfig
from .rpc import RPCConfig, SimulationControlRPCServer


DEFAULT_WAYPOINTS: list[tuple[float, float]] = [
    (0.0, 30.0),
    (30.0, 30.0),
    (30.0, -30.0),
    (-30.0, -30.0),
    (-30.0, 0.0),
    (-5.0, 0.0),
]


@dataclass
class SimulationConfig:
    """仿真参数。"""

    dt: float = 0.1
    duration_s: float = 120.0
    sim_profile: str = "strict-simulink"
    model_type: str = "surface"
    start: tuple[float, float] = (0.0, 0.0)
    yaw0_deg: float = 70.0
    initial_u_mps: float = 0.4
    initial_v_mps: float = 0.0
    initial_r_radps: float = 0.0
    waypoints: list[tuple[float, float]] = field(default_factory=lambda: list(DEFAULT_WAYPOINTS))
    switch_radius_m: float = 2.0
    strict_switch_xe_m: float = 4.0
    current_speed_mps: float = 0.2
    current_direction_deg: float = 45.0
    yaw_disturbance_nm: float = 0.0
    guidance: GuidanceConfig = field(
        default_factory=lambda: GuidanceConfig(algorithm="ALOS", lookahead_m=3.0, adaptive_gain=0.04)
    )
    pid: PIDConfig = field(default_factory=PIDConfig)
    speed: SpeedConfig = field(default_factory=SpeedConfig)
    mqtt: MQTTConfig = field(default_factory=MQTTConfig)
    udp: UDPConfig = field(default_factory=UDPConfig)
    dds: DDSConfig = field(default_factory=DDSConfig)
    rpc: RPCConfig = field(default_factory=RPCConfig)
    compass: CompassNoiseConfig = field(default_factory=CompassNoiseConfig)


class ASVSimulation:
    """高层仿真编排器。"""

    def __init__(
        self,
        config: SimulationConfig | None = None,
        model: MiniASVModel | Surface3DOFModel | None = None,
        publisher: TelemetryPublisher | None = None,
    ) -> None:
        self.config = config or SimulationConfig()
        self.model = model or (MiniASVModel() if self.config.model_type == "mini" else Surface3DOFModel())
        self.publisher = publisher or build_telemetry_publisher(
            TelemetryConfig(mqtt=self.config.mqtt, udp=self.config.udp, dds=self.config.dds)
        )
        self.flow = FlowConfig(
            direction_deg=self.config.current_direction_deg,
            velocity_mps=self.config.current_speed_mps,
        )
        if self.config.sim_profile == "strict-simulink":
            self.integrator = StrictSimulinkIntegrator(self.model, self.flow)
        else:
            self.integrator = EngineeringEulerIntegrator(self.model)
        self.compass = CompassSensor(self.config.compass)
        if self.config.sim_profile == "strict-simulink":
            self.waypoints = StrictSimulinkWaypointManager(
                self.config.waypoints,
                start=self.config.start,
                switch_xe_m=self.config.strict_switch_xe_m,
            )
            self.guidance = LOSGuidance(
                GuidanceConfig(
                    algorithm=self.config.guidance.algorithm,
                    lookahead_m=self.config.guidance.lookahead_m,
                    adaptive_gain=self.config.guidance.adaptive_gain,
                    sideslip_limit_rad=self.config.guidance.sideslip_limit_rad,
                    adaptive_gate_m=1.0,
                )
            )
        else:
            self.waypoints = WaypointManager(
                self.config.waypoints,
                start=self.config.start,
                switch_radius_m=self.config.switch_radius_m,
            )
            self.guidance = LOSGuidance(self.config.guidance)
        self.controller = PathFollowingController(
            HeadingPID(self.config.pid),
            SpeedToRpmController(self.config.speed),
        )
        self.state = self._initial_state()
        self.time_s = 0.0
        self.history: list[dict[str, Any]] = []
        self.last_control = ControlInput()
        self.paused = False
        self.stop_requested = False

    def _initial_state(self) -> VesselState:
        return VesselState(
            x=self.config.start[0],
            y=self.config.start[1],
            yaw=math.radians(self.config.yaw0_deg) % (2.0 * math.pi),
            u=self.config.initial_u_mps,
            v=self.config.initial_v_mps,
            r=self.config.initial_r_radps,
        )

    def reset(self) -> None:
        self.waypoints.reset()
        self.guidance.reset()
        self.controller.reset()
        self.compass.reset()
        self.state = self._initial_state()
        self.time_s = 0.0
        self.history.clear()
        self.last_control = ControlInput()
        self.paused = False
        self.stop_requested = False

    def handle_rpc(self, method: str, params: dict[str, Any] | None = None) -> Any:
        """Handle JSON-RPC control commands."""

        params = params or {}
        if method == "get_snapshot":
            return self.history[-1] if self.history else self._rpc_state()
        if method == "pause":
            self.paused = True
            return {"paused": self.paused}
        if method == "resume":
            self.paused = False
            return {"paused": self.paused}
        if method == "stop":
            self.stop_requested = True
            return {"stop_requested": self.stop_requested}
        if method == "reset":
            self.reset()
            return self._rpc_state()
        if method == "set_current":
            self.config.current_speed_mps = float(params.get("speed_mps", self.config.current_speed_mps))
            self.config.current_direction_deg = float(params.get("direction_deg", self.config.current_direction_deg))
            self._rebuild_flow_and_integrator()
            return {"speed_mps": self.config.current_speed_mps, "direction_deg": self.config.current_direction_deg}
        if method == "set_disturbance":
            self.config.yaw_disturbance_nm = float(
                params.get("yaw_disturbance_nm", params.get("n_disturb_nm", self.config.yaw_disturbance_nm))
            )
            return {"yaw_disturbance_nm": self.config.yaw_disturbance_nm}
        if method == "set_waypoints":
            raw_waypoints = params.get("waypoints")
            if not isinstance(raw_waypoints, list):
                raise ValueError("set_waypoints requires params.waypoints as a list")
            self.config.waypoints = [(float(item[0]), float(item[1])) for item in raw_waypoints]
            self._rebuild_waypoints()
            return {"waypoints": self.config.waypoints}
        if method == "set_controller_params":
            pid_params = params.get("pid") or {}
            speed_params = params.get("speed") or {}
            for key, value in pid_params.items():
                if not hasattr(self.config.pid, key):
                    raise ValueError(f"unknown PID parameter: {key}")
                setattr(self.config.pid, key, float(value))
            for key, value in speed_params.items():
                if not hasattr(self.config.speed, key):
                    raise ValueError(f"unknown speed parameter: {key}")
                setattr(self.config.speed, key, float(value))
            self._rebuild_controller()
            return {"pid": asdict(self.config.pid), "speed": asdict(self.config.speed)}
        raise ValueError(f"unknown RPC method: {method}")

    def _rpc_state(self) -> dict[str, Any]:
        return {
            "sim_time_s": round(self.time_s, 6),
            "state": self.state.to_dict(),
            "paused": self.paused,
            "stop_requested": self.stop_requested,
        }

    def _rebuild_flow_and_integrator(self) -> None:
        self.flow = FlowConfig(
            direction_deg=self.config.current_direction_deg,
            velocity_mps=self.config.current_speed_mps,
        )
        if self.config.sim_profile == "strict-simulink":
            self.integrator = StrictSimulinkIntegrator(self.model, self.flow)
        else:
            self.integrator = EngineeringEulerIntegrator(self.model)

    def _rebuild_waypoints(self) -> None:
        if self.config.sim_profile == "strict-simulink":
            self.waypoints = StrictSimulinkWaypointManager(
                self.config.waypoints,
                start=self.config.start,
                switch_xe_m=self.config.strict_switch_xe_m,
            )
        else:
            self.waypoints = WaypointManager(
                self.config.waypoints,
                start=self.config.start,
                switch_radius_m=self.config.switch_radius_m,
            )

    def _rebuild_controller(self) -> None:
        self.controller = PathFollowingController(
            HeadingPID(self.config.pid),
            SpeedToRpmController(self.config.speed),
        )

    def step(self) -> dict[str, Any]:
        """运行一个固定步长，并返回完整快照。"""

        if self.config.sim_profile == "strict-simulink":
            snapshot = self._step_strict_simulink()
        else:
            snapshot = self._step_engineering()
        self.history.append(snapshot)
        return snapshot

    def _step_strict_simulink(self) -> dict[str, Any]:
        dt = self.config.dt
        yaw_deg = wrap_degrees_360(math.degrees(self.state.yaw))
        env_before = strict_environment_state(
            self.flow,
            self.compass,
            yaw_rad=self.state.yaw,
            yaw_deg=yaw_deg,
            u_relative=self.state.u,
            v_relative=self.state.v,
            sim_time_s=self.time_s,
            dt=dt,
        )
        path_error = self.waypoints.update((self.state.x, self.state.y))
        guidance = self.guidance.calculate(path_error, dt)
        control, control_state = self.controller.update(
            guidance.desired_yaw_deg,
            self.state,
            dt,
            measured_yaw_deg=env_before.compass_yaw_deg,
        )
        control = ControlInput(
            rudder_rad=control.rudder_rad,
            rpm=control.rpm,
            bucket=control.bucket,
            thrust_n=control.thrust_n,
            yaw_disturbance_nm=self.config.yaw_disturbance_nm,
        )
        result = self.integrator.step(self.state, control, dt, env_before=env_before)
        self.state = result.state
        self.time_s += dt
        self.last_control = control
        return self._snapshot(guidance, control, control_state, result.environment, path_error.is_finished)

    def _step_engineering(self) -> dict[str, Any]:
        path_error = self.waypoints.update((self.state.x, self.state.y))
        guidance = self.guidance.calculate(path_error, self.config.dt)
        control, control_state = self.controller.update(guidance.desired_yaw_deg, self.state, self.config.dt)
        current_east, current_north = self._current_vector()
        result = self.integrator.step(
            self.state,
            control,
            self.config.dt,
            current_east=current_east,
            current_north=current_north,
        )
        self.state = result.state
        self.time_s += self.config.dt
        self.last_control = control
        return self._snapshot(guidance, control, control_state, result.environment, path_error.is_finished)

    def _snapshot(
        self,
        guidance: Any,
        control: ControlInput,
        control_state: Any,
        environment: EnvironmentState,
        finished: bool,
    ) -> dict[str, Any]:
        state_payload = {
            **self.state.to_dict(),
            "yaw_deg": wrap_degrees_360(math.degrees(self.state.yaw)),
            "true_course_deg": environment.true_course_deg,
            "beta_deg": environment.beta_deg,
            "compass_yaw_deg": environment.compass_yaw_deg,
        }
        return {
            "timestamp": time.time(),
            "sim_time_s": round(self.time_s, 6),
            "vessel_id": self.config.mqtt.vessel_id,
            "sim_profile": self.config.sim_profile,
            "model_type": self.config.model_type,
            "state": state_payload,
            "environment": environment.to_dict(),
            "guidance": guidance.to_dict(),
            "control": {
                **control.to_dict(),
                **control_state.to_dict(),
                "xprop_n": control.thrust_n,
                "n_disturb_nm": control.yaw_disturbance_nm,
            },
            "finished": finished,
        }

    def run(self, realtime: bool = False, history_path: str | Path | None = None) -> list[dict[str, Any]]:
        """运行到 ``duration_s`` 或航点完成。"""

        rpc_server = SimulationControlRPCServer(self.config.rpc, self)
        rpc_server.start()
        self.publisher.connect()
        self.publisher.publish_status("simulation started")
        next_publish = 0.0
        steps = int(self.config.duration_s / self.config.dt)
        try:
            for _ in range(steps):
                if self.stop_requested:
                    break
                while self.paused and not self.stop_requested:
                    time.sleep(0.05)
                if self.stop_requested:
                    break
                started = time.perf_counter()
                snapshot = self.step()
                if self.time_s + 1e-9 >= next_publish:
                    self.publisher.publish_state({
                        **snapshot["state"],
                        "sim_time_s": snapshot["sim_time_s"],
                        "sim_profile": snapshot["sim_profile"],
                        "environment": snapshot["environment"],
                        "guidance": snapshot["guidance"],
                        "finished": snapshot["finished"],
                    })
                    self.publisher.publish_control({
                        "sim_time_s": snapshot["sim_time_s"],
                        "vessel_id": self.config.mqtt.vessel_id,
                        "sim_profile": snapshot["sim_profile"],
                        "control": snapshot["control"],
                    })
                    next_publish += max(self.config.mqtt.publish_period_s, self.config.dt)
                if snapshot["finished"]:
                    break
                if realtime:
                    elapsed = time.perf_counter() - started
                    sleep_s = self.config.dt - elapsed
                    if sleep_s > 0:
                        time.sleep(sleep_s)
        finally:
            rpc_server.close()
            self.publisher.close()

        if history_path is not None:
            self.write_history(history_path)
        return self.history

    def write_history(self, path: str | Path) -> None:
        """以 JSON Lines 写出完整仿真历史。"""

        target = Path(path)
        with target.open("w", encoding="utf-8", newline="\n") as f:
            for item in self.history:
                f.write(json.dumps(item, ensure_ascii=False) + "\n")

    def _current_vector(self) -> tuple[float, float]:
        direction = math.radians(self.config.current_direction_deg)
        return (
            self.config.current_speed_mps * math.cos(direction),
            self.config.current_speed_mps * math.sin(direction),
        )


def _parse_waypoints(raw: str | None) -> list[tuple[float, float]]:
    if not raw:
        return list(DEFAULT_WAYPOINTS)
    waypoints: list[tuple[float, float]] = []
    for item in raw.split(";"):
        x, y = item.split(",")
        waypoints.append((float(x), float(y)))
    return waypoints


def build_config_from_args(args: argparse.Namespace) -> SimulationConfig:
    strict = args.sim_profile == "strict-simulink"
    current_speed = args.current_speed if args.current_speed is not None else (0.2 if strict else 0.0)
    current_direction = args.current_direction if args.current_direction is not None else (45.0 if strict else 0.0)
    initial_u = args.initial_u if args.initial_u is not None else (0.4 if strict else 0.0)
    mqtt = MQTTConfig(
        host=args.mqtt_host,
        port=args.mqtt_port,
        vessel_id=args.vessel_id,
        publish_period_s=args.publish_period,
        dry_run=args.mqtt_dry_run,
    )
    udp = UDPConfig(
        enabled=args.udp_enable,
        host=args.udp_host,
        port=args.udp_port,
        vessel_id=args.vessel_id,
        dry_run=args.udp_dry_run,
    )
    dds = DDSConfig(
        enabled=args.dds_enable,
        domain_id=args.dds_domain,
        vessel_id=args.vessel_id,
        topic_prefix=args.dds_topic_prefix,
        dry_run=args.dds_dry_run,
    )
    rpc = RPCConfig(
        enabled=args.rpc_enable,
        host=args.rpc_host,
        port=args.rpc_port,
    )
    return SimulationConfig(
        dt=args.dt,
        duration_s=args.duration,
        sim_profile=args.sim_profile,
        model_type=args.model,
        yaw0_deg=args.yaw0,
        initial_u_mps=initial_u,
        waypoints=_parse_waypoints(args.waypoints),
        current_speed_mps=current_speed,
        current_direction_deg=current_direction,
        yaw_disturbance_nm=args.n_disturb,
        guidance=GuidanceConfig(
            algorithm=args.guidance,
            lookahead_m=args.lookahead,
            adaptive_gain=args.adaptive_gain,
        ),
        speed=SpeedConfig(target_speed_mps=args.target_speed, thrust_n=args.xprop),
        mqtt=mqtt,
        udp=udp,
        dds=dds,
        rpc=rpc,
        compass=CompassNoiseConfig(seed=args.compass_seed, bias_seed=args.compass_bias_seed),
    )


def load_model(kind: str, path: Path):
    """Load local coefficient overrides without importing user code."""
    from .models import MiniASVCoefficients, Surface3DOFCoefficients

    coefficients, model = {
        "surface": (Surface3DOFCoefficients, Surface3DOFModel),
        "mini": (MiniASVCoefficients, MiniASVModel),
    }[kind]
    values = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(values, dict) or not values or values.keys() - asdict(coefficients()).keys():
        raise ValueError("Expected a nonempty object of known model coefficients")
    if any(type(v) not in (int, float) or not math.isfinite(v) for v in values.values()):
        raise ValueError("Coefficients must be finite numbers")
    return model(coefficients(**values))


def main(argv: Iterable[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="ASV 路径跟踪仿真与多协议通信")
    parser.add_argument("--duration", type=float, default=120.0, help="仿真总时长，单位 s")
    parser.add_argument("--dt", type=float, default=0.1, help="路径跟踪/动力学固定步长，单位 s")
    parser.add_argument(
        "--sim-profile",
        choices=["strict-simulink", "engineering"],
        default="strict-simulink",
        help="strict-simulink 按参考 Simulink 的计算顺序模拟；engineering 保留工程化运行方式",
    )
    parser.add_argument("--coefficients", type=Path, help="本地 JSON 模型系数覆盖")
    parser.add_argument("--model", choices=["surface", "mini"], default="surface", help="动力学模型")
    parser.add_argument("--yaw0", type=float, default=70.0, help="初始艏向角，单位 deg")
    parser.add_argument("--initial-u", type=float, default=None, help="初始相对纵向速度，strict 默认 0.4 m/s")
    parser.add_argument("--waypoints", type=str, default=None, help="航点串，如 '0,30;30,30;30,-30'")
    parser.add_argument("--guidance", choices=["LOS", "ALOS"], default="ALOS", help="导引律")
    parser.add_argument("--lookahead", type=float, default=3.0, help="LOS 前视距离 Klos/Delta，单位 m")
    parser.add_argument("--adaptive-gain", type=float, default=0.04, help="ALOS 侧滑估计增益")
    parser.add_argument("--target-speed", type=float, default=1.2, help="目标纵向速度，单位 m/s")
    parser.add_argument("--xprop", type=float, default=3.86, help="参考模型纵向推力 Xprop，单位 N")
    parser.add_argument("--n-disturb", type=float, default=0.0, help="艏摇扰动力矩 NDisturb，单位 N*m")
    parser.add_argument("--current-speed", type=float, default=None, help="水流速度，strict 默认 0.2 m/s")
    parser.add_argument("--current-direction", type=float, default=None, help="水流方向，strict 默认 45 deg")
    parser.add_argument("--compass-seed", type=int, default=1, help="罗盘随机噪声种子")
    parser.add_argument("--compass-bias-seed", type=int, default=2, help="罗盘偏置种子")
    parser.add_argument("--mqtt-host", type=str, default=None, help="MQTT broker 地址；不填则离线运行")
    parser.add_argument("--mqtt-port", type=int, default=1883, help="MQTT broker 端口")
    parser.add_argument("--mqtt-dry-run", action="store_true", help="强制不联网，只记录 MQTT payload")
    parser.add_argument("--publish-period", type=float, default=0.1, help="MQTT 发布时间间隔，单位 s")
    parser.add_argument("--udp-enable", action="store_true", help="启用 UDP 遥测发布")
    parser.add_argument("--udp-host", type=str, default=None, help="UDP 遥测目标地址")
    parser.add_argument("--udp-port", type=int, default=9000, help="UDP 遥测目标端口")
    parser.add_argument("--udp-dry-run", action="store_true", help="只记录 UDP payload，不发包")
    parser.add_argument("--dds-enable", action="store_true", help="启用 DDS 遥测发布")
    parser.add_argument("--dds-domain", type=int, default=0, help="DDS domain id")
    parser.add_argument("--dds-topic-prefix", type=str, default="asv", help="DDS 主题前缀")
    parser.add_argument("--dds-dry-run", action="store_true", help="只记录 DDS payload，不连接 DDS runtime")
    parser.add_argument("--rpc-enable", action="store_true", help="启用 TCP JSON-RPC 控制接口")
    parser.add_argument("--rpc-host", type=str, default="127.0.0.1", help="RPC 监听地址")
    parser.add_argument("--rpc-port", type=int, default=8765, help="RPC 监听端口")
    parser.add_argument("--vessel-id", type=str, default="asv-mini-001", help="船舶编号")
    parser.add_argument("--history", type=str, default=None, help="JSON Lines 历史输出路径")
    parser.add_argument("--realtime", action="store_true", help="按真实时间节拍运行")
    args = parser.parse_args(list(argv) if argv is not None else None)

    model = load_model(args.model, args.coefficients) if args.coefficients else None
    sim = ASVSimulation(build_config_from_args(args), model=model)
    history = sim.run(realtime=args.realtime, history_path=args.history)
    final = history[-1] if history else {"state": asdict(sim.state)}
    print(json.dumps(final, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
