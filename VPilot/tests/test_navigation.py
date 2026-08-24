from pathlib import Path

import pytest

import deepgtav.client as client_module
from deepgtav.messages import Dataset, GoToLocation, Scenario, Start, Stop
from navigation import (
    FixedTargetProvider,
    NavigationMonitor,
    NavigationMonitorConfig,
    NavigationTarget,
    QueuedTargetProvider,
    RandomRoadTargetProvider,
    TaskState,
    coerce_position,
    load_road_targets,
)
from navigation_task import NavigationTaskRunner, parse_args


def target(name="target", x=100.0, y=0.0, z=0.0):
    return NavigationTarget(name=name, x=x, y=y, z=z, source="test")


def test_coerce_position_rejects_invalid_telemetry():
    assert coerce_position([1, 2, 3]) == (1.0, 2.0, 3.0)
    assert coerce_position([1, 2]) is None
    assert coerce_position("1,2,3") is None
    assert coerce_position([1, float("nan"), 3]) is None


def test_fixed_and_queued_providers_are_bounded():
    first = target("first")
    second = target("second")
    fixed = FixedTargetProvider(first)
    assert fixed.next_target(None, []) == first
    assert fixed.next_target(None, []) is None

    queued = QueuedTargetProvider([first])
    queued.add_target(second)
    assert queued.next_target(None, []) == first
    assert queued.next_target(None, [first]) == second
    assert queued.next_target(None, [first, second]) is None


def test_random_road_provider_avoids_the_current_point():
    first = target("first", x=0.0)
    second = target("second", x=100.0)
    provider = RandomRoadTargetProvider(
        [first, second], seed=2049, minimum_distance=50.0
    )
    assert provider.next_target((0.0, 0.0, 0.0), []) == second
    assert provider.next_target((100.0, 0.0, 0.0), [second]) == first


def test_reviewed_road_point_file_has_the_validated_route_endpoints():
    points_path = Path(__file__).parents[1] / "verified_road_points.json"
    points = load_road_targets(points_path)
    assert {point.name for point in points} == {
        "validated_route_start_20260824",
        "validated_route_target_20260824",
    }
    assert all(point.source.startswith("reports/") for point in points)


def test_monitor_detects_arrival_before_timeout():
    monitor = NavigationMonitor(
        target(),
        NavigationMonitorConfig(arrival_radius=5.0, timeout_seconds=10.0),
        started_at=0.0,
    )
    update = monitor.update([98.0, 0.0, 0.0], 1.0, now=10.0)
    assert update.state is TaskState.REACHED
    assert update.distance_to_target == pytest.approx(2.0)


def test_monitor_detects_timeout():
    monitor = NavigationMonitor(
        target(),
        NavigationMonitorConfig(arrival_radius=5.0, timeout_seconds=10.0),
        started_at=0.0,
    )
    update = monitor.update([0.0, 0.0, 0.0], 0.0, now=10.0)
    assert update.state is TaskState.TIMEOUT


def test_monitor_detects_stationary_vehicle_over_full_window():
    monitor = NavigationMonitor(
        target(),
        NavigationMonitorConfig(
            arrival_radius=5.0,
            timeout_seconds=100.0,
            stuck_grace_seconds=20.0,
            stuck_window_seconds=30.0,
            stuck_min_movement=3.0,
            stuck_max_speed=0.5,
        ),
        started_at=0.0,
    )
    for now in (0.0, 10.0, 20.0):
        assert monitor.update([0.0, 0.0, 0.0], 0.0, now=now).state is TaskState.RUNNING
    update = monitor.update([0.0, 0.0, 0.0], 0.0, now=30.0)
    assert update.state is TaskState.STUCK
    assert update.movement_in_window == pytest.approx(0.0)


def test_monitor_does_not_mark_a_moving_vehicle_stuck():
    monitor = NavigationMonitor(
        target(),
        NavigationMonitorConfig(
            arrival_radius=5.0,
            timeout_seconds=100.0,
            stuck_grace_seconds=20.0,
            stuck_window_seconds=30.0,
            stuck_min_movement=3.0,
            stuck_max_speed=0.5,
        ),
        started_at=0.0,
    )
    for now, x in ((0.0, 0.0), (10.0, 2.0), (20.0, 4.0), (30.0, 6.0)):
        update = monitor.update([x, 0.0, 0.0], 1.0, now=now)
    assert update.state is TaskState.RUNNING
    assert update.movement_in_window == pytest.approx(6.0)


def test_monitor_stops_after_repeated_missing_locations():
    monitor = NavigationMonitor(
        target(),
        NavigationMonitorConfig(
            arrival_radius=5.0,
            timeout_seconds=100.0,
            max_missing_updates=3,
        ),
        started_at=0.0,
    )
    assert monitor.update(None, None, now=1.0).state is TaskState.RUNNING
    assert monitor.update([], None, now=2.0).state is TaskState.RUNNING
    assert monitor.update("bad", None, now=3.0).state is TaskState.INVALID_TELEMETRY


class FakeSocket:
    def __init__(self):
        self.endpoint = None

    def connect(self, endpoint):
        self.endpoint = endpoint


class FakeContext:
    def __init__(self):
        self.created_socket = FakeSocket()

    def socket(self, socket_type):
        del socket_type
        return self.created_socket


def test_client_honors_configured_host_and_port(monkeypatch):
    context = FakeContext()
    monkeypatch.setattr(client_module.zmq, "Context", lambda: context)
    client_module.Client(ip="192.0.2.10", port=9123)
    assert context.created_socket.endpoint == "tcp://192.0.2.10:9123"


class FakeClient:
    def __init__(self, messages):
        self.messages = iter(messages)
        self.sent = []

    def sendMessage(self, message):
        self.sent.append(message)
        return True

    def recvMessage(self):
        return next(self.messages)


class FakeLogger:
    def __init__(self):
        self.events = []

    def emit(self, event, **fields):
        self.events.append((event, fields))


def test_runner_closes_the_mocked_python_to_gta_task_loop():
    args = parse_args(["--startup-settle-seconds", "0"])
    destination = target("nearby", x=10.0)
    client = FakeClient(
        [
            {"location": [0.0, 0.0, 0.0], "speed": 0.0, "time": [12, 0, 0]},
            {"location": [10.0, 0.0, 0.0], "speed": 1.0, "time": [12, 0, 1]},
        ]
    )
    logger = FakeLogger()
    runner = NavigationTaskRunner(
        client=client,
        provider=FixedTargetProvider(destination),
        args=args,
        logger=logger,
        diagnostics=lambda: {},
        health_check=lambda: True,
        clock=lambda: 0.0,
        sleeper=lambda seconds: None,
    )

    result = runner.run(Scenario(), Dataset())

    assert result.status == "PASS"
    assert result.exit_reason == "all_targets_reached"
    assert result.tasks_completed == 1
    assert [type(message) for message in client.sent] == [Start, GoToLocation, Stop]
    assert any(event == "position_update" for event, _ in logger.events)
    assert any(event == "task_result" for event, _ in logger.events)
