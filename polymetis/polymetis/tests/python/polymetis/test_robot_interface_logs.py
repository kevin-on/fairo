from unittest.mock import Mock, call, sentinel

import pytest
import torch

from polymetis import robot_interface
from polymetis_pb2 import LogInterval, RobotState


@pytest.fixture
def robot(monkeypatch):
    # Skip construction entirely so no connection or robot metadata is needed.
    robot = robot_interface.RobotInterface.__new__(robot_interface.RobotInterface)
    robot.channel = Mock()
    robot.grpc_connection = Mock()
    robot.grpc_connection.SetController.return_value = LogInterval(start=4, end=-1)
    robot.grpc_connection.GetEpisodeInterval.side_effect = [
        LogInterval(start=4, end=-1),
        LogInterval(start=4, end=6),
    ]
    robot.grpc_connection.GetRobotStateLog.return_value = iter([RobotState()])
    robot.grpc_connection.TerminateController.return_value = LogInterval(start=4, end=6)
    robot._get_msg_generator = Mock(return_value=lambda: iter(()))
    monkeypatch.setattr(robot_interface.torch.jit, "script", lambda policy: policy)
    monkeypatch.setattr(robot_interface.time, "sleep", Mock())
    return robot


@pytest.mark.parametrize(
    "kwargs, expect_log",
    [({}, True), ({"return_log": True}, True), ({"return_log": False}, False)],
)
def test_blocking_waits_for_completion(robot, kwargs, expect_log):
    result = robot.send_torch_policy(sentinel.policy, **kwargs)

    assert robot.grpc_connection.GetEpisodeInterval.call_count == 2
    assert robot_interface.time.sleep.call_args_list == [
        call(1.0 / robot_interface.POLLING_RATE),
        call(1.0 / robot_interface.POLLING_RATE),
    ]
    calls = [entry[0] for entry in robot.grpc_connection.mock_calls]
    expected = ["SetController", "GetEpisodeInterval", "GetEpisodeInterval"]
    if expect_log:
        assert result == [RobotState()]
        robot.grpc_connection.GetRobotStateLog.assert_called_once_with(
            LogInterval(start=4, end=6)
        )
        expected.append("GetRobotStateLog")
    else:
        assert result is None
        robot.grpc_connection.GetRobotStateLog.assert_not_called()
    assert calls == expected


@pytest.mark.parametrize("return_log", [True, False])
def test_nonblocking_does_not_wait_or_download(robot, return_log):
    result = robot.send_torch_policy(
        sentinel.policy, blocking=False, return_log=return_log
    )

    assert result is None
    robot.grpc_connection.SetController.assert_called_once()
    robot.grpc_connection.GetEpisodeInterval.assert_not_called()
    robot.grpc_connection.GetRobotStateLog.assert_not_called()
    robot_interface.time.sleep.assert_not_called()


@pytest.mark.parametrize("return_log", [True, False])
def test_blocking_timeout_still_applies(robot, monkeypatch, return_log):
    robot.grpc_connection.GetEpisodeInterval.side_effect = None
    robot.grpc_connection.GetEpisodeInterval.return_value = LogInterval(start=4, end=-1)
    monkeypatch.setattr(robot_interface.time, "time", Mock(side_effect=[0, 0.2, 1.1]))

    with pytest.raises(TimeoutError, match="Operation timed out"):
        robot.send_torch_policy(sentinel.policy, timeout=1, return_log=return_log)

    assert robot.grpc_connection.GetEpisodeInterval.call_count == 2
    robot_interface.time.sleep.assert_called_once_with(1.0 / robot_interface.POLLING_RATE)
    robot.grpc_connection.GetRobotStateLog.assert_not_called()


@pytest.mark.parametrize("return_log", [True, False])
def test_mirror_forwards_return_log(robot, return_log):
    robot.mirror_sim_robot = Mock()
    robot.mirror_sim_robot.send_torch_policy.return_value = sentinel.mirror_result

    result = robot.send_torch_policy(
        sentinel.policy, blocking=True, timeout=2, use_mirror=True, return_log=return_log
    )

    assert result is sentinel.mirror_result
    robot.mirror_sim_robot.send_torch_policy.assert_called_once_with(
        sentinel.policy, True, 2, use_mirror=False, return_log=return_log
    )
    assert robot.grpc_connection.mock_calls == []


def test_move_forwards_options_and_waits_without_log(robot, monkeypatch):
    positions = torch.zeros(7)
    robot.get_joint_positions = Mock(return_value=positions)
    robot._adaptive_time_to_go = Mock(return_value=1)
    robot.robot_model = Mock()
    robot.hz = 1000
    robot.use_grav_comp = True
    robot.Kq_default = robot.Kqd_default = torch.ones(7)
    robot.Kx_default = robot.Kxd_default = torch.ones(6)
    monkeypatch.setattr(
        robot_interface.toco.planning,
        "generate_joint_space_min_jerk",
        Mock(return_value=[{"position": positions, "velocity": positions}]),
    )
    monkeypatch.setattr(
        robot_interface.toco.policies,
        "JointTrajectoryExecutor",
        Mock(return_value=sentinel.policy),
    )

    result = robot.move_to_joint_positions(
        positions, time_to_go=1, blocking=True, return_log=False
    )

    assert result is None
    robot.grpc_connection.SetController.assert_called_once()
    assert robot.grpc_connection.GetEpisodeInterval.call_count == 2
    robot.grpc_connection.GetRobotStateLog.assert_not_called()


def test_terminate_without_log_still_sends_termination(robot):
    result = robot.terminate_current_policy(return_log=False)

    assert result is None
    robot.grpc_connection.TerminateController.assert_called_once_with(robot_interface.EMPTY)
    robot.grpc_connection.GetRobotStateLog.assert_not_called()
