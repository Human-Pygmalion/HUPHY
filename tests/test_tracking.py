"""SuperMimic 모션 추종 꾸러미 (`control/tracking.py`, `config/policies/supermimic_track3`).

    PYTHONPATH=src python3 -m pytest tests/test_tracking.py -q

러너(`tracking_runner.py`)는 릴리스 것 그대로라 여기서는 **감싼 부분**을 고정함.

    꾸러미 확인   실행 파일의 sha256, 러너가 바뀌면 안 불러옴
    단위·이름     huphy(도, right_leg/knee) <-> 러너(rad, R_knee_joint)
    재현          릴리스 기록(traces/)의 센서 값을 넣으면 같은 목표각

onnxruntime 이 없으면 네트워크를 쓰는 시험은 건너뜀 (`pip install onnxruntime`).
"""

import importlib.util
import math
import shutil
from pathlib import Path

import numpy as np
import pytest

from huphy.control import deploy, tracking

ROOT = Path(__file__).resolve().parent.parent
PACKAGE = ROOT / "config" / "policies" / "supermimic_track3"
MOTIONS = ("A08", "C02", "B03")
TRACE_TOL_RAD = 1e-4
"""릴리스 `example_loop.py` 의 허용치와 같음."""

needs_ort = pytest.mark.skipif(
    importlib.util.find_spec("onnxruntime") is None, reason="onnxruntime 없음")


def observation_from(trace, i, order):
    obs = {}
    for name, p, v in zip(order, trace["motor_pos"][i], trace["motor_vel"][i]):
        obs[f"{name}.pos"] = math.degrees(p)
        obs[f"{name}.vel"] = math.degrees(v)
    return obs


class TestPackage:
    def test_it_is_a_tracking_package(self):
        assert tracking.is_package(PACKAGE)

    def test_other_packages_are_not(self):
        for name in ("walk", "newwalk", "fastsac_walk", "motion545"):
            assert not tracking.is_package(ROOT / "config" / "policies" / name)

    def test_motions(self):
        assert tracking.motion_names(PACKAGE) == list(MOTIONS)

    def test_runtime_files_match_the_release_sums(self):
        sums = tracking.verify(PACKAGE)
        assert set(sums) >= {"tracking_runner.py", "policy.onnx", "deploy_contract.json",
                             "linkage_table.npz", "policy_selftest.npz",
                             "motions/A08.npz", "motions/C02.npz", "motions/B03.npz"}

    def test_a_changed_runner_is_refused(self, tmp_path):
        """러너는 코드라서 바뀌었으면 불러오지 않음."""
        copy = tmp_path / "pkg"
        shutil.copytree(PACKAGE, copy, ignore=shutil.ignore_patterns("traces", "policy.onnx"))
        (copy / "policy.onnx").symlink_to(PACKAGE / "policy.onnx")
        with open(copy / "tracking_runner.py", "a") as f:
            f.write("\n# changed\n")
        with pytest.raises(tracking.TrackingError, match="tracking_runner.py"):
            tracking.verify(copy)

    def test_a_missing_motion_file_is_refused(self, tmp_path):
        copy = tmp_path / "pkg"
        shutil.copytree(PACKAGE, copy, ignore=shutil.ignore_patterns("traces", "policy.onnx"))
        (copy / "policy.onnx").symlink_to(PACKAGE / "policy.onnx")
        (copy / "motions" / "B03.npz").unlink()
        with pytest.raises(tracking.TrackingError, match="B03"):
            tracking.verify(copy)

    def test_deploy_load_does_not_read_it(self):
        """계약 형식이 달라 deploy.load 로는 안 읽힘 -- 그래서 tracking_node 가 따로 있음."""
        with pytest.raises(deploy.ContractError, match="tracking_node"):
            deploy.load(PACKAGE)

    def test_commandless_has_a_name_and_no_commands(self):
        """패드(gamepad_node)가 보는 모양."""
        c = tracking.Commandless(PACKAGE)
        assert c.name == "supermimic_track3" and c.commands == {}

    def test_obs_names(self):
        names = tracking.obs_names(tracking.contract(PACKAGE))
        assert len(names) == 66
        assert names[0] == "joint_pos_rel.R_hip_pitch_joint"
        assert names[-1] == "last_action.L_crank_B_joint"


@needs_ort
class TestTracker:
    @pytest.fixture(scope="class")
    def c02(self):
        return tracking.load(PACKAGE, "C02")

    def test_self_test(self, c02):
        assert c02.selftest_error < tracking.SELFTEST_TOL

    def test_motor_names_are_the_robot_names(self, c02):
        assert c02.order == [deploy.robot_name(j) for j in c02.mjcf_order]
        assert c02.hz == 50.0

    def test_start_pose_is_the_contract_one_in_degrees(self, c02):
        pose = tracking.contract(PACKAGE)["motions"]["C02"]["start_pose_rad"]
        for h, m in zip(c02.order, c02.mjcf_order):
            assert c02.start_pose_deg[h] == pytest.approx(math.degrees(pose[m]), abs=1e-3)

    def test_unknown_motion(self):
        with pytest.raises(tracking.TrackingError, match="A08"):
            tracking.load(PACKAGE, "X99")

    def test_unknown_end_hold(self):
        with pytest.raises(tracking.TrackingError, match="end_hold"):
            tracking.load(PACKAGE, "C02", end_hold="stop")

    def test_a_missing_velocity_is_not_zero(self, c02):
        """속도가 0 으로 들어가면 정책은 서 있는 것으로 봄 -- 채우지 않고 멈춤."""
        c02.reset((1.0, 0.0, 0.0, 0.0))
        obs = {f"{n}.pos": 0.0 for n in c02.order}
        with pytest.raises(ValueError, match="vel"):
            c02.step(obs, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0))

    def test_a_bad_quaternion_is_refused(self, c02):
        with pytest.raises(ValueError, match="쿼터니언"):
            c02.reset((0.0, 0.0, 0.0, 0.0))

    @pytest.mark.parametrize("motion", MOTIONS)
    def test_the_release_trace_is_reproduced(self, motion):
        """릴리스 `example_loop.py` 와 같은 일을 huphy 단위로 함."""
        t = tracking.load(PACKAGE, motion)
        trace = np.load(PACKAGE / "traces" / f"{motion}.npz")
        assert [str(n) for n in trace["motor_names"]] == t.mjcf_order
        t.reset(trace["quat"][0])
        worst = 0.0
        for i in range(len(trace["quat"])):
            if i == int(trace["hold_start_steps"]):
                t.start()
            out = t.step(observation_from(trace, i, t.order), trace["gyro"][i], trace["quat"][i])
            got = np.radians([out[n] for n in t.order])
            worst = max(worst, float(np.abs(got - trace["target"][i]).max()))
        assert worst < TRACE_TOL_RAD
        assert t.phase == "hold_end"
        assert t.outside_linkage_table == 0

    def test_phases(self):
        t = tracking.load(PACKAGE, "A08")
        assert t.phase == "not_reset"
        t.reset((1.0, 0.0, 0.0, 0.0))
        assert t.phase == "hold_start"
        t.start()
        assert t.phase == "play"
        with pytest.raises(RuntimeError):
            t.start()
