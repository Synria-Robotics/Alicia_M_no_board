"""Position interface contract; no serial/CAN connection is created."""
from types import SimpleNamespace

import pytest
from api.robot import Robot
from api.gripper import Gripper
from api import _native


@pytest.mark.parametrize('target', [1000., 97., 0., 500.])
@pytest.mark.parametrize('wait', [False, True])
def test_position_target_forwards_wait_and_limits(target, wait):
    calls = []
    native = SimpleNamespace(set_gripper_target=lambda *args: calls.append(args) or True)
    robot = Robot.__new__(Robot)
    robot._robot = native
    assert robot.set_gripper_target(target, speed=150, wait_for_completion=wait,
                                    tolerance=12, timeout_sec=.25)
    assert calls == [(target, 150., wait, 12, .25)]


def test_close_is_an_async_zero_position_target():
    calls = []
    native = SimpleNamespace(set_gripper_target=lambda *args: calls.append(args) or True)
    assert Gripper(native).close(150)
    assert calls == [(0., 150., False, None, None)]


def test_installed_native_has_position_api_without_guarded_close():
    for method in ['set_gripper_target', 'cancel_gripper_motion', 'check_gripper_motion']:
        assert hasattr(_native.Robot, method)
    for method in ['gripper_close', 'gripper_hold']:
        assert not hasattr(_native.Robot, method)
