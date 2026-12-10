"""IMU 가 멈춘 것을 터미널에 찍는지 — **`rclpy` 가 있어야 돎** (없으면 건너뜀).

    source /opt/ros/humble/setup.bash
    PYTHONPATH=ros/huphy_ros:src:$PYTHONPATH python3 -m pytest tests/test_ros_imu_stale.py -q

`ControlNode` 를 통째로 안 세움 -- 그러려면 CAN 이 열려야 함. `_watch_imu` 는
`self._imu_gap` 과 `self.get_logger()` 만 쓰므로 그 둘만 있는 가짜에 묶어 부름.

2026-11-20·11-23 에 newwalk 실물 기록 14개가 자세 관측이 상수인 채로 찍혔음.
발행 때 ROS 타임스탬프를 새로 찍어서 받는 쪽 `Freshness` 가 안 걸렸기 때문임.
여기서 보는 것은 **드라이버가 박은 `stamp`** 라 그 문제를 피해 가는지임.
"""

import importlib.util
import sys
import types

import pytest

pytest.importorskip("rclpy", reason="ROS 2 가 source 되어 있지 않음")
pytest.importorskip("huphy_ros", reason="ros/huphy_ros 가 경로에 없음")

# 메시지 꾸러미(`huphy_ros_interfaces`)는 colcon 으로 빌드해야 생김. `_watch_imu`
# 는 메시지를 안 쓰므로, 빌드 안 된 기계에서도 돌게 자리만 채워 둠. 이 꾸러미가
# 실제로 있으면 그것을 그대로 씀.
if importlib.util.find_spec("huphy_ros_interfaces") is None:
    pkg = types.ModuleType("huphy_ros_interfaces")
    msg = types.ModuleType("huphy_ros_interfaces.msg")
    for name in ("ControlInfo", "LatencyBatch", "MotorExtra"):
        setattr(msg, name, type(name, (), {}))
    pkg.msg = msg
    sys.modules["huphy_ros_interfaces"] = pkg
    sys.modules["huphy_ros_interfaces.msg"] = msg

from huphy_ros.control_node import ControlNode              # noqa: E402
from huphy_ros.freshness import IMU_REMIND_S, IMU_STALE_S   # noqa: E402

from huphy.sensors.base import ImuState                     # noqa: E402


class Said:
    """경고 줄만 모으는 가짜 노드."""

    def __init__(self):
        self._imu_gap = {}
        self.lines = []

    def get_logger(self):
        return self

    def warning(self, line):
        self.lines.append(line)

    def tick(self, *, age_s, now, valid=True):
        """그 나이의 값을 그 시각에 본 것으로 함."""
        state = ImuState(stamp=now - age_s, is_valid=valid)
        ControlNode._watch_imu(self, "main", state, now=now)
        return self.lines


def test_fresh_says_nothing():
    """정상 갱신(10ms)에는 한 줄도 안 찍음. 안 그러면 경고가 묻힘."""
    s = Said()
    for k in range(500):
        s.tick(age_s=0.010, now=100.0 + k * 0.01)
    assert s.lines == []


def test_one_or_two_missed_packets_say_nothing():
    """한두 개 빠지는 것은 넘김 -- 실물에서 평소 94~100% 만 갱신됨."""
    s = Said()
    s.tick(age_s=0.020, now=100.0)
    s.tick(age_s=IMU_STALE_S, now=100.1)      # 문턱 자체는 아직 아님
    assert s.lines == []


def test_frozen_imu_is_said_once_then_reminded():
    """굳으면 한 번 찍고, 끊긴 채면 IMU_REMIND_S 마다 한 줄씩."""
    s = Said()
    s.tick(age_s=0.0, now=100.0)
    s.tick(age_s=0.11, now=100.11)
    assert len(s.lines) == 1 and "끊김" in s.lines[0] and "0.11초" in s.lines[0]

    # 1초 동안 100Hz 로 또 봐도 늘지 않음 (초당 100줄이 쏟아지면 안 됨)
    for k in range(100):
        s.tick(age_s=0.11 + k * 0.01, now=100.11 + k * 0.01)
    assert len(s.lines) == 1

    s.tick(age_s=IMU_REMIND_S + 0.2, now=100.11 + IMU_REMIND_S + 0.2)
    assert len(s.lines) == 2 and "아직 끊김" in s.lines[1]


def test_recovery_says_how_long_it_was_out():
    """돌아오면 끊겼던 길이를 찍음. 그 길이는 본 나이의 최대값임."""
    s = Said()
    s.tick(age_s=0.5, now=100.0)
    s.tick(age_s=2.4, now=101.9)
    s.tick(age_s=0.01, now=102.0)
    assert len(s.lines) == 2
    assert "돌아옴" in s.lines[1] and "2.40초" in s.lines[1]
    # 돌아온 뒤에는 다시 조용함
    s.tick(age_s=0.01, now=102.01)
    assert len(s.lines) == 2


def test_never_received_is_said_differently():
    """한 번도 못 받았으면 `age_ms` 가 -1 임 (`sensors/base.py` 규약)."""
    s = Said()
    s.tick(age_s=0.0, now=100.0, valid=False)
    assert len(s.lines) == 1 and "한 번도 못 받음" in s.lines[0]


def test_robot_is_not_stopped():
    """**경고만 함.** 멈추거나 모드를 바꾸는 호출이 없는지 -- 가짜에 그런 것이
    없는데도 끝까지 돌면 안 부른 것임 (걷는 중 감쇠는 넘어짐이라 넣지 않았음)."""
    s = Said()
    for k in range(300):
        s.tick(age_s=0.01 + k * 0.1, now=100.0 + k * 0.1)
    assert all("끊김" in x or "한 번도" in x for x in s.lines)
