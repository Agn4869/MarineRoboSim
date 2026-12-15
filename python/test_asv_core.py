import json
import math
import socket

from asv.angles import wrap_degrees_180, wrap_degrees_360
from asv.communications import DDSConfig, UDPConfig, UDPTransportPublisher
from asv.coordinates import GeoReference, enu_to_latlon, latlon_to_enu
from asv.diagnostics import DiagnosticThresholds, run_diagnostics, summarize_history
from asv.environment import CompassNoiseConfig, CompassSensor, FlowConfig, body_flow_components, strict_environment_state
from asv.guidance import GuidanceConfig, LOSGuidance, StrictSimulinkWaypointManager, WaypointManager
from asv.integrators import EngineeringEulerIntegrator, StrictSimulinkIntegrator
from asv.models import ControlInput, MiniASVModel, Surface3DOFModel, VesselState
from asv.rpc import RPCConfig, SimulationControlRPCServer
from asv.simulation import ASVSimulation, SimulationConfig


def test_angle_wrapping_matches_control_ranges():
    assert wrap_degrees_360(370.0) == 10.0
    assert wrap_degrees_360(-10.0) == 350.0
    assert wrap_degrees_180(190.0) == -170.0
    assert wrap_degrees_180(-190.0) == 170.0


def test_latlon_enu_roundtrip_small_area():
    ref = GeoReference(lat0=10.0, lon0=20.0)
    gps_points = [(10.0002, 20.0003)]
    enu = latlon_to_enu(gps_points, ref)
    back = enu_to_latlon(enu, ref)
    assert abs(back[0][0] - gps_points[0][0]) < 1e-5
    assert abs(back[0][1] - gps_points[0][1]) < 1e-5


def test_los_guidance_points_back_to_path():
    manager = WaypointManager([(30.0, 0.0)], start=(0.0, 0.0), switch_radius_m=1.0)
    error = manager.update((5.0, 5.0))
    guidance = LOSGuidance(GuidanceConfig(algorithm="LOS", lookahead_m=5.0))
    output = guidance.calculate(error, dt=0.1)
    assert output.desired_yaw_rad < 0.0
    assert math.isclose(error.cross_track_m, -5.0)


def test_alos_strict_gate_holds_hat_alpha_far_from_path():
    manager = WaypointManager([(30.0, 0.0)], start=(0.0, 0.0), switch_radius_m=1.0)
    error = manager.update((5.0, 5.0))
    guidance = LOSGuidance(GuidanceConfig(algorithm="ALOS", lookahead_m=3.0, adaptive_gain=0.04, adaptive_gate_m=1.0))
    output = guidance.calculate(error, dt=0.1)
    assert math.isclose(output.estimated_sideslip_rad, 0.0)
    assert "estimated_sideslip_deg" in output.to_dict()


def test_strict_waypoint_switch_uses_falling_edge_of_xe_minus_four():
    manager = StrictSimulinkWaypointManager([(10.0, 0.0), (20.0, 0.0)], start=(0.0, 0.0), switch_xe_m=4.0)
    first = manager.update((0.0, 0.0))
    assert first.waypoint_id == 1
    before_trigger = manager.update((5.5, 0.0))
    assert before_trigger.waypoint_id == 1
    after_trigger = manager.update((6.1, 0.0))
    assert after_trigger.waypoint_id == 2
    assert not after_trigger.is_finished


def test_flow_components_match_reference_equations():
    flow_u, flow_v = body_flow_components(FlowConfig(direction_deg=45.0, velocity_mps=0.2), yaw_rad=0.0)
    expected = 0.2 * math.sqrt(2.0) / 2.0
    assert math.isclose(flow_u, expected, rel_tol=1e-9)
    assert math.isclose(flow_v, expected, rel_tol=1e-9)


def test_compass_sensor_bias_sampling_and_filter_are_deterministic():
    sensor = CompassSensor(CompassNoiseConfig(seed=1, bias_seed=2, bias_deg=3.0))
    yaw1 = sensor.measure(true_yaw_deg=10.0, sim_time_s=0.0, dt=0.1)
    first_noise = sensor.noise_deg
    yaw2 = sensor.measure(true_yaw_deg=10.0, sim_time_s=0.1, dt=0.1)
    assert sensor.bias_deg == 3.0
    assert first_noise != 0.0
    assert yaw1 != yaw2


def test_simulation_runs_and_records_mqtt_payloads():
    config = SimulationConfig(duration_s=3.0, dt=0.1, sim_profile="strict-simulink")
    config.mqtt.dry_run = True
    sim = ASVSimulation(config)
    history = sim.run()
    assert history
    assert sim.publisher.messages
    assert "state" in history[-1]
    assert "environment" in history[-1]
    assert "control" in history[-1]
    assert "compass_yaw_deg" in history[-1]["state"]
    assert "n_disturb_nm" in history[-1]["control"]
    assert history[-1]["sim_time_s"] > 0


def test_simulation_can_fan_out_to_udp_and_dds_dry_run_transports():
    config = SimulationConfig(duration_s=0.2, dt=0.1, sim_profile="strict-simulink")
    config.mqtt.dry_run = True
    config.udp = UDPConfig(enabled=True, dry_run=True, vessel_id=config.mqtt.vessel_id)
    config.dds = DDSConfig(enabled=True, dry_run=True, vessel_id=config.mqtt.vessel_id)

    sim = ASVSimulation(config)
    history = sim.run()

    assert history
    topics = [topic for topic, _ in sim.publisher.messages]
    assert topics.count(f"asv/{config.mqtt.vessel_id}/state") >= 3
    assert topics.count(f"asv/{config.mqtt.vessel_id}/control") >= 3


def test_udp_transport_sends_json_datagram_to_loopback_socket():
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    receiver.bind(("127.0.0.1", 0))
    receiver.settimeout(1.0)
    try:
        host, port = receiver.getsockname()
        publisher = UDPTransportPublisher(UDPConfig(enabled=True, host=host, port=port))
        publisher.connect()
        publisher.publish_state({"sim_time_s": 0.1, "x": 1.0})

        packets = [json.loads(receiver.recvfrom(4096)[0].decode("utf-8")) for _ in range(2)]
    finally:
        publisher.close()
        receiver.close()

    assert packets[-1]["topic"] == "asv/asv-mini-001/state"
    assert packets[-1]["payload"]["x"] == 1.0


def test_rpc_control_methods_update_simulation_state():
    config = SimulationConfig(duration_s=1.0, dt=0.1)
    config.mqtt.dry_run = True
    sim = ASVSimulation(config)

    assert sim.handle_rpc("pause") == {"paused": True}
    assert sim.handle_rpc("resume") == {"paused": False}
    assert sim.handle_rpc("set_current", {"speed_mps": 0.3, "direction_deg": 60.0}) == {
        "speed_mps": 0.3,
        "direction_deg": 60.0,
    }
    assert sim.flow.velocity_mps == 0.3
    assert sim.handle_rpc("set_disturbance", {"n_disturb_nm": 0.2}) == {"yaw_disturbance_nm": 0.2}
    assert sim.handle_rpc("set_waypoints", {"waypoints": [[0.0, 10.0], [5.0, 10.0]]}) == {
        "waypoints": [(0.0, 10.0), (5.0, 10.0)]
    }
    assert sim.handle_rpc("stop") == {"stop_requested": True}


def test_rpc_server_accepts_json_rpc_request_over_tcp():
    config = SimulationConfig(duration_s=1.0, dt=0.1)
    config.mqtt.dry_run = True
    sim = ASVSimulation(config)
    server = SimulationControlRPCServer(RPCConfig(enabled=True, port=0), sim)
    server.start()
    try:
        assert server.address is not None
        with socket.create_connection(server.address, timeout=1.0) as client:
            request = {"jsonrpc": "2.0", "id": 1, "method": "set_disturbance", "params": {"yaw_disturbance_nm": 0.4}}
            client.sendall((json.dumps(request) + "\n").encode("utf-8"))
            response = json.loads(client.makefile("r", encoding="utf-8").readline())
    finally:
        server.close()

    assert response["id"] == 1
    assert response["result"] == {"yaw_disturbance_nm": 0.4}


def test_engineering_mini_profile_still_runs():
    config = SimulationConfig(duration_s=1.0, dt=0.1, sim_profile="engineering", model_type="mini")
    config.mqtt.dry_run = True
    sim = ASVSimulation(config)
    history = sim.run()
    assert history[-1]["model_type"] == "mini"
    assert "rpm" in history[-1]["control"]
    assert "bucket" in history[-1]["control"]


def test_ship_models_expose_example_heading_autopilot_profiles():
    surface = Surface3DOFModel()
    mini = MiniASVModel()

    assert surface.heading_autopilot.name == "surface-3dof-strict-heading-autopilot"
    assert mini.heading_autopilot.name == "asv-mini-example-heading-autopilot"

    controller = surface.create_heading_autopilot()
    control, state = controller.update(
        desired_yaw_deg=20.0,
        state=VesselState(yaw=0.0, u=0.4),
        dt=0.1,
        measured_yaw_deg=0.0,
    )
    assert state.rudder_deg == 20.0
    assert control.thrust_n == surface.heading_autopilot.thrust_n


def test_engineering_integrator_advances_mini_model_state():
    model = MiniASVModel()
    state = VesselState(x=1.0, y=-2.0, yaw=0.3, u=0.8, v=0.05, r=0.01)
    control = ControlInput(rudder_rad=math.radians(5.0), rpm=6.0, bucket=0.0)

    result = EngineeringEulerIntegrator(model).step(
        state,
        control,
        dt=0.1,
        current_east=0.2,
        current_north=-0.1,
    )

    assert result.state != state
    assert math.isfinite(result.state.u)
    assert math.isfinite(result.state.v)
    assert math.isfinite(result.state.r)
    assert math.isclose(result.environment.flow_u_mps, 0.2)
    assert math.isclose(result.environment.flow_v_mps, -0.1)


def test_strict_integrator_preserves_simulink_position_integration_order():
    model = Surface3DOFModel()
    flow = FlowConfig(direction_deg=45.0, velocity_mps=0.2)
    compass = CompassSensor(CompassNoiseConfig(seed=1, bias_seed=2, bias_deg=0.0))
    state = VesselState(x=2.0, y=3.0, yaw=math.radians(70.0), u=0.4, v=0.0, r=0.0)
    env_before = strict_environment_state(
        flow,
        compass,
        yaw_rad=state.yaw,
        yaw_deg=70.0,
        u_relative=state.u,
        v_relative=state.v,
        sim_time_s=0.0,
        dt=0.1,
    )

    result = StrictSimulinkIntegrator(model, flow).step(
        state,
        ControlInput(thrust_n=3.86),
        dt=0.1,
        env_before=env_before,
    )

    assert math.isclose(result.state.x, state.x + 0.1 * env_before.x_dot_mps)
    assert math.isclose(result.state.y, state.y + 0.1 * env_before.y_dot_mps)
    assert result.environment.compass_yaw_deg == env_before.compass_yaw_deg
    assert result.environment.absolute_u_mps != state.u


def test_diagnostics_summary_reports_stable_finished_history():
    history = [
        {
            "sim_time_s": 0.1,
            "sim_profile": "strict-simulink",
            "model_type": "surface",
            "finished": False,
            "state": {"x": 0.0, "y": 0.0, "u": 0.4, "v": 0.0, "r": 0.0, "beta_deg": 0.0, "yaw_deg": 70.0},
            "control": {"rudder_deg": 0.0, "yaw_error_deg": 2.0},
            "guidance": {
                "estimated_sideslip_deg": 0.0,
                "desired_yaw_deg": 70.0,
                "path_error": {"cross_track_m": 0.2, "distance_to_target_m": 4.0, "target": [0.0, 30.0]},
            },
        },
        {
            "sim_time_s": 1.0,
            "sim_profile": "strict-simulink",
            "model_type": "surface",
            "finished": True,
            "state": {"x": -4.9, "y": 0.1, "u": 1.0, "v": 0.02, "r": 0.01, "beta_deg": 1.0, "yaw_deg": 0.0},
            "control": {"rudder_deg": 1.0, "yaw_error_deg": 0.3},
            "guidance": {
                "estimated_sideslip_deg": 1.0,
                "desired_yaw_deg": 0.0,
                "path_error": {"cross_track_m": 0.1, "distance_to_target_m": 0.2, "target": [-5.0, 0.0]},
            },
        },
    ]

    summary = summarize_history(history)

    assert summary["finished"] is True
    assert summary["metrics"]["max_abs_u_mps"] == 1.0
    assert summary["findings"][0]["severity"] == "ok"


def test_diagnostics_flags_nonfinite_and_rudder_saturation(tmp_path):
    history = [
        {
            "sim_time_s": 0.1,
            "sim_profile": "engineering",
            "model_type": "mini",
            "finished": False,
            "state": {"x": 0.0, "y": 0.0, "u": 10.0, "v": 0.0, "r": float("nan"), "beta_deg": 0.0, "yaw_deg": 0.0},
            "control": {"rudder_deg": 20.0, "yaw_error_deg": 170.0},
            "guidance": {
                "estimated_sideslip_deg": 0.0,
                "desired_yaw_deg": 180.0,
                "path_error": {"cross_track_m": 12.0, "distance_to_target_m": 40.0, "target": [30.0, 30.0]},
            },
        }
        for _ in range(4)
    ]
    history_path = tmp_path / "history.jsonl"
    with history_path.open("w", encoding="utf-8", newline="\n") as f:
        for item in history:
            f.write(json.dumps(item, allow_nan=True) + "\n")

    result = run_diagnostics(
        history_path,
        tmp_path / "diagnostics",
        thresholds=DiagnosticThresholds(max_abs_u_mps=5.0, cross_track_warn_m=8.0),
        plots=False,
    )
    codes = {finding["code"] for finding in result["findings"]}

    assert {"nonfinite", "max_u", "cross_track", "rudder_saturation", "not_finished"} <= codes
    assert (tmp_path / "diagnostics" / "diagnostic_summary.md").exists()


def test_local_coefficients_do_not_change_defaults(tmp_path):
    import pytest
    from asv.simulation import load_model

    path = tmp_path / "local.json"
    path.write_text('{"m": 40}')
    assert load_model("surface", path).coefficients.m == 40
    assert Surface3DOFModel().coefficients.m != 40
    for payload in ('{"m": 40}', '{"a_11": true}', '{"a_11": NaN}', '[]'):
        path.write_text(payload)
        with pytest.raises(ValueError):
            load_model("mini", path)


def test_standalone_courses(tmp_path, monkeypatch):
    import asv_demo

    monkeypatch.setattr(asv_demo, "OUTPUT", tmp_path)
    rows, route = asv_demo.simulate()
    end = json.loads((tmp_path / "surface.jsonl").read_text().splitlines()[-1])
    assert end["finished"] and 0 < rows[-1, 0] <= 260
    assert math.dist(rows[-1, 1:3], route[-1]) < 4.1
    mini, _ = asv_demo.simulate(mini=True)
    assert mini.shape == (600, 7)
