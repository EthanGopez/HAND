"""Pose-dependent command rejection using a real Lite6 URDF, no arm or GUI."""
import math
from pathlib import Path
from unittest.mock import MagicMock, patch
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from hand_teleop.mouse_teleop_node import MouseInput, MouseTeleop
from hand_teleop.singularity_filter import (
    SerialModel, SingularityFilter, fresh_feedback, joint_positions,
)

DESCRIPTION = (Path(__file__).parent/'fixtures/lite6_restricted.urdf').read_text()
POSE = [204.42974751901605, -11.143871979962466, 21.808630095310633,
        21.060790975538644, 32.95440599050424, -155.56641027220473]


@pytest.fixture
def simulated_filter():
    # This fixture changes J1 in a simulated model only; physical bounds stay restricted.
    robot = ET.fromstring(DESCRIPTION)
    limit = robot.find("joint[@name='joint1']/limit")
    limit.set('lower', str(-2*math.pi)); limit.set('upper', str(2*math.pi))
    # The predictive tests below were written against the original strict
    # filter (full 6D condition, warning 17, halt 25); keep them on it so that
    # logic stays covered. The relaxed defaults have their own tests further down.
    return SingularityFilter(SerialModel(ET.tostring(robot, encoding='unicode')),
                             warning=17.0, halt=25.0, translation_only=False)


@pytest.fixture
def default_filter():
    robot = ET.fromstring(DESCRIPTION)
    limit = robot.find("joint[@name='joint1']/limit")
    limit.set('lower', str(-2*math.pi)); limit.set('upper', str(2*math.pi))
    return SingularityFilter(SerialModel(ET.tostring(robot, encoding='unicode')))


def positions(degrees=POSE):
    return {f'joint{i+1}': math.radians(v) for i,v in enumerate(degrees)}


@pytest.mark.parametrize('axis,sign,blocked', [
    (0,1,True), (0,-1,False), (1,1,True), (1,-1,False), (2,1,False), (2,-1,True),
])
def test_only_directions_approaching_singularity_are_blocked(simulated_filter, axis, sign, blocked):
    velocity = [0.,0.,0.]; velocity[axis] = sign*0.01
    decision = simulated_filter.filter(velocity, positions())
    assert decision.blocked is blocked
    assert decision.condition == pytest.approx(18.2002, abs=0.001)
    assert decision.velocity == ((0.,0.,0.) if blocked else tuple(velocity))


def test_same_mouse_direction_changes_with_robot_pose(simulated_filter):
    assert simulated_filter.filter((0.01,0,0), positions()).blocked
    changed = list(POSE); changed[0] -= 180
    assert not simulated_filter.filter((0.01,0,0), positions(changed)).blocked


def test_diagonal_is_rejected_whole_without_steering_in_another_direction(simulated_filter):
    decision = simulated_filter.filter((0.01,0.01,0), positions())
    assert decision.blocked
    assert decision.velocity == (0.,0.,0.)


def test_singular_pose_cannot_generate_nan_commands(simulated_filter):
    decision = simulated_filter.filter((0.01,0,0), positions([0]*6))
    assert decision.blocked
    assert decision.velocity == (0.,0.,0.)
    assert 'singularity' in decision.reason


def test_existing_physical_joint_ranges_are_never_widened():
    guard = SingularityFilter(SerialModel(DESCRIPTION))
    decision = guard.filter((0,0,0.01), positions())
    assert decision.blocked
    assert 'joint1' in decision.reason and 'configured joint limits' in decision.reason
    assert guard.model.upper[0] == pytest.approx(math.radians(178.2))


@pytest.mark.parametrize('velocity', [(float('nan'),0,0), (0,float('inf'),0), (0,0)])
def test_invalid_requests_fail_closed(simulated_filter, velocity):
    decision = simulated_filter.filter(velocity, positions())
    assert decision.blocked
    assert all(math.isfinite(v) and v == 0 for v in decision.velocity)


def test_missing_joint_values_fail_closed(simulated_filter):
    assert simulated_filter.filter((0.01,0,0), {}).blocked


def test_valid_stationary_input_is_zero(simulated_filter):
    decision = simulated_filter.filter((0,0,0), positions())
    assert not decision.blocked
    assert decision.velocity == (0.,0.,0.)


@pytest.mark.parametrize('stamp,received,ros_now,wall_now,expected', [
    (10_000_000_000, 1.0, 10_100_000_000, 1.1, True),
    (10_000_000_000, 1.0, 10_300_000_000, 1.1, False),
    (10_000_000_000, 1.0, 10_100_000_000, 1.3, False),
    (10_000_000_000, 1.0, 9_900_000_000, 1.1, False),
    (None, None, 10_000_000_000, 1.0, False),
])
def test_feedback_must_be_fresh_in_both_clocks(stamp, received, ros_now, wall_now, expected):
    assert fresh_feedback(stamp, received, ros_now, wall_now) is expected


@pytest.mark.parametrize('names,values', [
    (['joint1','joint1'], [0,0]), (['joint1'], []), (['joint1'], [float('nan')]),
])
def test_malformed_joint_messages_are_rejected(names, values):
    with pytest.raises(ValueError):
        joint_positions(names,values)


def test_jacobian_matches_independently_validated_condition(simulated_filter):
    model = simulated_filter.model
    q = np.array(list(positions().values()))
    jacobian = model.jacobian(q)
    # Check singular values against the previously validated independent FK implementation.
    assert np.linalg.cond(jacobian) == pytest.approx(18.200189734954037, rel=1e-7)
    assert np.linalg.matrix_rank(jacobian) == 6


def test_ui_tick_publishes_zero_for_blocked_drag_and_discards_it(simulated_filter):
    node = object.__new__(MouseTeleop)
    node.guard = simulated_filter; node.guard_error = ''
    node.positions = positions()
    node.joint_stamp_ns = 10_000_000_000; node.joint_received_wall = 0.0
    node.get_clock = MagicMock()
    node.get_clock.return_value.now.return_value.nanoseconds = 10_000_000_000
    node.controls = MouseInput(0.05,0.001)
    node.controls.start(0,0,0.0); node.controls.select_shift(True)
    node.controls.move(0,-0.5)  # Shift + drag up requests +X, blocked at this pose.
    node.last_tick = 0.0
    node.status = MagicMock(); node.guard_status = MagicMock()
    node.root = MagicMock(); node.publish = MagicMock()
    with patch('hand_teleop.mouse_teleop_node.rclpy.ok', return_value=True), \
            patch('hand_teleop.mouse_teleop_node.rclpy.spin_once'), \
            patch('hand_teleop.mouse_teleop_node.time.monotonic', return_value=0.05):
        node.tick()
    node.publish.assert_called_once_with((0.,0.,0.))
    assert 'BLOCKED' in node.status.set.call_args.args[0]
    assert 'singularity' in node.guard_status.set.call_args.args[0]
    # Held but stationary on the following tick cannot replay the discarded pixels.
    assert node.controls.velocity(0.1) == (0.,0.,0.)
    with patch('hand_teleop.mouse_teleop_node.rclpy.ok', return_value=True), \
            patch('hand_teleop.mouse_teleop_node.rclpy.spin_once'), \
            patch('hand_teleop.mouse_teleop_node.time.monotonic', return_value=0.15):
        node.tick()
    assert 'Last blocked input:' in node.guard_status.set.call_args.args[0]
    assert 'singularity' in node.guard_status.set.call_args.args[0]


def test_stale_pose_disarms_mouse_before_publishing(simulated_filter):
    node = object.__new__(MouseTeleop)
    node.guard = simulated_filter
    node.positions = positions()
    node.joint_stamp_ns = 10_000_000_000; node.joint_received_wall = 0.0
    node.get_clock = MagicMock()
    node.get_clock.return_value.now.return_value.nanoseconds = 11_000_000_000
    node.controls = MouseInput(0.05)
    node.controls.start(0,0,0); node.controls.move(10,0)
    decision = node.filter_velocity((0,-0.01,0),1.0)
    assert decision.blocked and decision.velocity == (0.,0.,0.)
    assert not node.controls.active


# Defaults: translation-only condition, warning 25, halt 30, escape moves allowed.
NEAR_SINGULAR = [37.6, 131.8, 159.0, -112.8, -7.2, -9.9]    # translation condition 35.7
WRIST_SINGULAR = [20, -30, 60, 10, 0, 15]                   # joint5 = 0


def test_defaults_are_relaxed_and_never_exceed_servos_hard_stop(default_filter):
    assert (default_filter.warning, default_filter.halt) == (25.0, 30.0)
    assert default_filter.translation_only
    with pytest.raises(ValueError):
        SingularityFilter(default_filter.model, warning=25.0, halt=31.0)


def test_wrist_singularity_does_not_block_translation(default_filter):
    q = positions(WRIST_SINGULAR)
    angles = np.array([q[n] for n in default_filter.model.names])
    assert np.linalg.cond(default_filter.model.jacobian(angles)) > 1e6
    decision = default_filter.filter((0.01, 0, 0), q)
    assert not decision.blocked and decision.condition < 5


def test_full_6d_mode_still_sees_the_wrist_singularity(default_filter):
    strict = SingularityFilter(default_filter.model, translation_only=False)
    q = positions(WRIST_SINGULAR)
    assert strict.filter((0.01, 0, 0), q).condition > 1e6
    assert default_filter.filter((0.01, 0, 0), q).condition < 5


@pytest.mark.parametrize('axis,sign,blocked', [
    (0,1,False), (0,-1,True), (1,1,False), (1,-1,True), (2,1,False), (2,-1,True),
])
def test_over_halt_only_moves_that_improve_the_condition_are_allowed(
        default_filter, axis, sign, blocked):
    velocity = [0.,0.,0.]; velocity[axis] = sign*0.01
    decision = default_filter.filter(velocity, positions(NEAR_SINGULAR))
    assert decision.condition > default_filter.halt
    assert decision.blocked is blocked
    assert decision.velocity == ((0.,0.,0.) if blocked else tuple(velocity))


def test_over_halt_stationary_command_stays_blocked(default_filter):
    assert default_filter.filter((0,0,0), positions(NEAR_SINGULAR)).blocked


def test_exactly_singular_pose_has_no_escape(default_filter):
    # A rank-deficient Jacobian has infinite condition, so prediction is not trusted.
    deficient = np.eye(6); deficient[2, 2] = 0.
    assert default_filter.condition(deficient) == math.inf
    default_filter.model.jacobian = lambda angles: deficient
    decision = default_filter.filter((0.01, 0, 0), positions())
    assert decision.blocked and decision.velocity == (0., 0., 0.)
    assert 'singularity' in decision.reason


# Joint-limit escape: joint1's physical limit is 178.2 deg; POSE has it at 204.4 deg.
INSIDE_MARGIN = [176.0] + POSE[1:]


@pytest.mark.parametrize('velocity,blocked', [
    ((-0.01, 0, 0), False), ((0, 0.01, 0), False),
    ((0.01, 0, 0), True), ((0, -0.01, 0), True), ((0, 0, 0.01), True), ((0, 0, -0.01), True),
])
def test_joint_outside_limits_may_only_move_back_inside(velocity, blocked):
    guard = SingularityFilter(SerialModel(DESCRIPTION))
    decision = guard.filter(velocity, positions())
    assert decision.blocked is blocked
    if blocked:
        assert 'joint1' in decision.reason and 'configured joint limits' in decision.reason
        assert decision.velocity == (0., 0., 0.)
    else:
        assert decision.velocity == tuple(float(v) for v in velocity)


def test_joint_outside_limits_with_no_motion_stays_blocked():
    decision = SingularityFilter(SerialModel(DESCRIPTION)).filter((0, 0, 0), positions())
    assert decision.blocked and 'configured joint limits' in decision.reason


@pytest.mark.parametrize('velocity,blocked', [
    ((0.01, 0, 0), False), ((0, 0.01, 0), False),
    ((-0.01, 0, 0), True), ((0, -0.01, 0), True), ((0, 0, 0.01), True),
])
def test_joint_inside_margin_may_only_move_away_from_the_limit(velocity, blocked):
    decision = SingularityFilter(SerialModel(DESCRIPTION)).filter(velocity, positions(INSIDE_MARGIN))
    assert decision.blocked is blocked
    if blocked:
        assert 'joint1' in decision.reason and 'configured joint limit' in decision.reason
