from types import SimpleNamespace
from pathlib import Path
import sys

SIM_DIR = str(Path(__file__).resolve().parents[1])
if SIM_DIR not in sys.path:
    sys.path.insert(0, SIM_DIR)

from coordinator import Coordinator
from config import ROBOT_SPEED, MCDA_SLOW_SPEED_RATIO, STATE_MOVING, STATE_YIELDING


class DummyWarehouse:
    pickup_points = []
    dropoff_points = []

    def find_path_ara(self, *args, **kwargs):
        return None

    def pixel_to_grid(self, x, y):
        return int(x // 40), int(y // 40)


class DummyRobot:
    id = 1
    position = (100.0, 100.0)
    x = 100.0
    y = 100.0
    path = [(100.0, 100.0), (300.0, 100.0)]
    path_index = 0
    state = STATE_MOVING
    prev_state = STATE_MOVING
    speed = 2.0
    mcda_action = "WAITING"
    mcda_route_risk = 0.0
    mcda_score = 0.0

    def set_state(self, state, dwell_frames=0):
        self.prev_state = self.state
        self.state = state
        self.speed = 0.0 if state == STATE_YIELDING else 2.0


def test_path_risk_samples_map_and_falls_back_when_unavailable():
    coordinator = Coordinator.__new__(Coordinator)
    coordinator.risk_map = SimpleNamespace(risk_at=lambda x, y: 0.6)
    assert coordinator._path_risk([(0, 0), (80, 0)]) == 0.6
    coordinator.risk_map = object()
    assert coordinator._path_risk([(0, 0), (80, 0)]) == 0.0


def test_detour_is_unavailable_when_pathfinder_has_no_route():
    coordinator = Coordinator(DummyWarehouse(), [], [])
    assert coordinator._make_detour(DummyRobot(), None) is None


def test_mcda_slow_action_sets_physical_robot_speed():
    robot = DummyRobot()
    coordinator = Coordinator(DummyWarehouse(), [robot], [])
    winner = SimpleNamespace(
        action=SimpleNamespace(action_id="OPT_SLOW", route_risk=0.25),
        composite_score=0.7,
    )
    coordinator.graph = SimpleNamespace(execute=lambda *args, **kwargs: winner)
    coordinator._decide_and_apply(robot, None, 300.0)
    assert robot.mcda_action == "OPT_SLOW"
    assert abs(robot.speed - ROBOT_SPEED * MCDA_SLOW_SPEED_RATIO) < 1e-9


def test_simulation_weights_keep_low_risk_unaware_encounter_moving():
    robot = DummyRobot()
    coordinator = Coordinator(DummyWarehouse(), [robot], [])
    coordinator.set_scenario("unaware")
    coordinator._decide_and_apply(robot, None, 176.0)
    assert robot.mcda_action == "OPT_CRUISE"
    assert robot.speed > 0.0


def test_clear_route_selects_nominal_cruise_speed():
    robot = DummyRobot()
    coordinator = Coordinator(DummyWarehouse(), [robot], [])
    coordinator._decide_and_apply(robot, None, 500.0)
    assert robot.mcda_action == "OPT_CRUISE"
    assert robot.speed == ROBOT_SPEED


def test_near_human_selects_slow_instead_of_cruising():
    robot = DummyRobot()
    human = SimpleNamespace(id=1, position=(196.0, 100.0), angle=3.14159)
    coordinator = Coordinator(DummyWarehouse(), [robot], [human])
    coordinator._decide_and_apply(robot, human, 96.0)
    assert robot.mcda_action == "OPT_SLOW"
    assert 0.0 < robot.speed < ROBOT_SPEED


def test_mcda_detour_action_replaces_path_and_sets_reroute_speed():
    robot = DummyRobot()
    coordinator = Coordinator(DummyWarehouse(), [robot], [])
    detour = [(100.0, 100.0), (100.0, 180.0), (300.0, 100.0)]
    coordinator._make_detour = lambda *args: detour
    winner = SimpleNamespace(
        action=SimpleNamespace(action_id="OPT_DETOUR", route_risk=0.1),
        composite_score=0.8,
    )
    coordinator.graph = SimpleNamespace(execute=lambda *args, **kwargs: winner)
    coordinator._decide_and_apply(robot, None, 300.0)
    assert robot.mcda_action == "OPT_DETOUR"
    assert robot.state == "REROUTING"
    assert 1.59 < robot.speed < 1.61
    assert robot.path == detour


def test_inner_proxemic_zone_overrides_mcda_with_emergency_stop():
    robot = DummyRobot()
    human = SimpleNamespace(id=1, position=(140.0, 100.0), angle=0.0)
    robot.distance_to = lambda x, y: 40.0
    coordinator = Coordinator(DummyWarehouse(), [robot], [human])
    coordinator.update()
    assert robot.state == STATE_YIELDING
    assert robot.mcda_action == "EMERGENCY_STOP"

