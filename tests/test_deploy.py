"""정책 꾸러미 공통 실행기(`control/deploy.py`) 테스트 — 하드웨어 없이 돎.

    PYTHONPATH=src python3 -m pytest tests/test_deploy.py -q

`config/policies/` 의 **진짜 꾸러미 셋**을 읽음.

    walk   계약을 이 저장소가 씀 (옛 walk.py 값 그대로)
    stair_slope    walk 49999 에서 이어 학습. 전진만 (wz 범위가 [0, 0])
    squat        학습 쪽 export_deploy.py 가 만든 계약 그대로. 참조 입출력 24쌍
    newwalk      관찰 45칸 (vy 가 있음). fastsac_walk 의 배치 기준
    fastsac_walk FastSAC 가중치 (format=fast_sac). 체크포인트 셋, 참조 입출력 32쌍씩
"""

import json
import math
import shutil
from pathlib import Path

import numpy as np
import pytest

from huphy.control import deploy
from huphy.sensors.base import ImuState

POLICIES = Path(__file__).resolve().parent.parent / "config" / "policies"
WALK = deploy.load(POLICIES / "walk")
STAIRS = deploy.load(POLICIES / "stair_slope")
SQUAT = deploy.load(POLICIES / "squat")
NEWWALK = deploy.load(POLICIES / "newwalk")
FASTSAC = deploy.load(POLICIES / "fastsac_walk")
FASTSAC_CHECKPOINTS = ("kpkd08to12", "kpkd09to11", "kpkd07to09")


class FakeImu:
    def __init__(self, state=None):
        self.state = state or ImuState(gyro_dps=(0.0, 0.0, 0.0), gravity=(0.0, 0.0, -1.0))

    def read(self):
        return self.state


def at_pose(policy, shift=0.0):
    return {f"{j}.pos": v + shift for j, v in policy.default_pose_deg.items()}


# ===========================================================================
# 관절 이름
# ===========================================================================
class TestNames:
    @pytest.mark.parametrize("contract, robot", [
        ("R_hip_pitch_joint", "right_leg/hip_pitch"),
        ("L_knee_joint", "left_leg/knee"),
        ("R_crank_A_joint", "right_leg/ankle_a"),
        ("L_crank_B_joint", "left_leg/ankle_b"),
    ])
    def test_contract_names_map_to_robot_names(self, contract, robot):
        assert deploy.robot_name(contract) == robot

    @pytest.mark.parametrize("bad", ["R_ankle_pitch_joint", "X_knee_joint", "R_knee"])
    def test_unknown_names_are_refused(self, bad):
        with pytest.raises(deploy.ContractError):
            deploy.robot_name(bad)


# ===========================================================================
# 계약 읽기
# ===========================================================================
class TestWalkContract:
    """옛 `control/walk.py` 상수와 같은 값이어야 함."""

    def test_shape(self):
        assert WALK.obs_dim == 44 and len(WALK.order) == 12 and WALK.hz == 50.0
        assert WALK.order[0] == "right_leg/hip_pitch" and WALK.order[6] == "left_leg/hip_pitch"

    def test_default_pose_is_the_old_table(self):
        assert WALK.default_pose_deg["right_leg/hip_pitch"] == pytest.approx(-10.0268)
        assert WALK.default_pose_deg["right_leg/knee"] == pytest.approx(20.0535)
        assert WALK.default_pose_deg["left_leg/ankle_b"] == pytest.approx(8.4150)

    def test_limits_are_the_old_table(self):
        assert WALK.limits_deg["right_leg/knee"] == pytest.approx((6.0, 114.0003))
        assert WALK.limits_deg["left_leg/ankle_a"] == pytest.approx((-61.8794, 61.8794))

    def test_commands_are_vx_wz_without_limits(self):
        assert sorted(WALK.commands) == ["vx", "wz"]
        assert all(c.max_rate is None and c.start == 0.0 for c in WALK.commands.values())

    def test_obs_names_keep_the_old_log_columns(self):
        assert WALK.obs_names[:3] == ("obs/gyro/x", "obs/gyro/y", "obs/gyro/z")
        assert WALK.obs_names[6] == "obs/q_prev/right_leg/hip_pitch"
        assert WALK.obs_names[18] == "obs/q/right_leg/hip_pitch"
        assert WALK.obs_names[-2:] == ("obs/cmd/vx", "obs/cmd/wz")
        assert len(set(WALK.obs_names)) == 44


class TestStairsContract:
    """`walk` 49999 에서 이어 학습한 것. 관찰·행동은 같고 명령만 다름."""

    def test_the_observation_and_action_layout_match_walk(self):
        assert STAIRS.obs_dim == WALK.obs_dim == 44
        assert STAIRS.order == WALK.order
        assert STAIRS.hz == WALK.hz == 50.0
        assert STAIRS.obs_names == WALK.obs_names

    def test_the_default_pose_matches_walk(self):
        """두 꾸러미의 deploy.yaml 이 소수점 자리수만 다름. 1e-4 도 안에서 같아야 함."""
        for joint, value in WALK.default_pose_deg.items():
            assert STAIRS.default_pose_deg[joint] == pytest.approx(value, abs=1e-4)

    def test_the_joint_limits_match_walk(self):
        for joint, (low, high) in WALK.limits_deg.items():
            assert STAIRS.limits_deg[joint] == pytest.approx((low, high), abs=1e-4)

    def test_yaw_is_pinned_to_zero(self):
        """전진만 학습해서 wz 범위가 한 점임. 여기가 바뀌면 안 돌던 정책에 회전을 넣음."""
        assert STAIRS.commands["wz"].range == (0.0, 0.0)
        assert STAIRS.commands["vx"].range == (0.0, 2.0)

    def _command_slots(self, **targets):
        """`--cmd`/teleop 값을 넣고 신경망이 실제로 받은 42·43번 칸을 냄."""
        seen = []
        runner = STAIRS.runner(
            lambda v: seen.append(v) or np.zeros(12),
            commands=deploy.Commands(STAIRS.commands.values(), targets=targets),
        )
        runner.step(at_pose(STAIRS), FakeImu().read())
        return seen[0][42], seen[0][43]

    def test_a_yaw_command_is_zeroed_before_it_reaches_the_network(self):
        vx, wz = self._command_slots(vx=0.4, wz=1.5)
        assert vx == pytest.approx(0.4)
        assert wz == 0.0

    def test_a_forward_command_above_the_trained_range_is_clipped(self):
        vx, _ = self._command_slots(vx=9.0)
        assert vx == pytest.approx(2.0)

    def test_a_backward_command_is_clipped_to_zero(self):
        vx, _ = self._command_slots(vx=-1.0)
        assert vx == 0.0


class TestSquatContract:
    def test_shape(self):
        assert SQUAT.obs_dim == 43 and len(SQUAT.order) == 12 and SQUAT.hz == 50.0
        assert SQUAT.order == WALK.order

    def test_default_pose_differs_from_walk(self):
        """README 경고 표: hip roll/yaw, 크랭크가 다름. hip pitch/knee 는 같음."""
        assert SQUAT.default_pose_deg["right_leg/hip_roll"] == pytest.approx(math.degrees(0.05))
        assert SQUAT.default_pose_deg["right_leg/ankle_a"] == pytest.approx(math.degrees(0.106983))
        assert SQUAT.default_pose_deg["right_leg/knee"] == pytest.approx(
            WALK.default_pose_deg["right_leg/knee"], abs=1e-3)

    def test_crank_clip_is_narrower(self):
        assert SQUAT.limits_deg["right_leg/ankle_a"] == pytest.approx(
            (-math.degrees(0.95), math.degrees(0.95)))

    def test_h_star(self):
        h = SQUAT.commands["h_star"]
        assert h.start == pytest.approx(0.8914)
        assert h.range == (0.65, 0.895)
        assert h.max_rate == pytest.approx(0.1)


class TestFastSacContract:
    """FastSAC 로 학습한 평지 걷기. 칸 배치는 newwalk 과 같고 기본 자세가 다름."""

    def test_the_observation_and_action_layout_match_newwalk(self):
        assert FASTSAC.obs_dim == NEWWALK.obs_dim == 45
        assert FASTSAC.order == NEWWALK.order
        assert FASTSAC.hz == NEWWALK.hz == 50.0
        assert FASTSAC.obs_names == NEWWALK.obs_names
        assert FASTSAC.scale == NEWWALK.scale

    def test_the_default_pose_bends_the_knee_more_than_newwalk(self):
        """학습 쪽 INIT_STATE_KNEEBENT. R/L 은 부호 반대."""
        pose = FASTSAC.default_pose_deg
        assert pose["right_leg/knee"] == pytest.approx(math.degrees(0.5), abs=1e-5)
        assert pose["left_leg/knee"] == pytest.approx(-math.degrees(0.5), abs=1e-5)
        assert pose["right_leg/hip_pitch"] == pytest.approx(-math.degrees(0.32), abs=1e-5)
        assert pose["left_leg/hip_pitch"] == pytest.approx(math.degrees(0.32), abs=1e-5)
        assert pose["right_leg/ankle_a"] == pytest.approx(math.degrees(0.14800816774368286))
        assert pose["right_leg/ankle_b"] == pytest.approx(math.degrees(-0.15105895698070526))
        assert pose["right_leg/knee"] > NEWWALK.default_pose_deg["right_leg/knee"]

    def test_the_joint_limits_match_newwalk(self):
        for joint, (low, high) in NEWWALK.limits_deg.items():
            assert FASTSAC.limits_deg[joint] == pytest.approx((low, high), abs=1e-4)

    def test_commands(self):
        assert FASTSAC.commands["vx"].range == (-1.5, 1.5)
        assert FASTSAC.commands["vy"].range == (-1.0, 1.0)
        assert FASTSAC.commands["wz"].range == (-1.0, 1.0)

    def test_every_checkpoint_is_fast_sac(self):
        assert tuple(FASTSAC.checkpoints) == FASTSAC_CHECKPOINTS
        assert {c["format"] for c in FASTSAC.checkpoints.values()} == {"fast_sac"}


# ===========================================================================
# 가중치 — 모터를 켜기 전 검사
# ===========================================================================
class TestLoadModel:
    @pytest.mark.parametrize("checkpoint", ["5000", "4500", "4000"])
    def test_squat_matches_the_training_golden(self, checkpoint):
        model = SQUAT.load_model(checkpoint)
        assert model.golden_max_diff < deploy.GOLDEN_TOL

    def test_default_checkpoint(self):
        """계약의 `default_checkpoint` 가 실제로 실린 체크포인트여야 함.

        번호를 여기 적어 두면 계약에 체크포인트를 더할 때마다 어긋남 (49999 를 넣고
        기본을 옮겼을 때 실제로 그랬음). 계약에서 읽어 맞추는 것으로 바꿈.
        """
        for policy in (WALK, STAIRS, SQUAT, FASTSAC):
            assert policy.load_model().checkpoint == policy.default_checkpoint

    @pytest.mark.parametrize("checkpoint", FASTSAC_CHECKPOINTS)
    def test_fastsac_matches_the_training_golden(self, checkpoint):
        """릴리스 reference_io.npz (원본 PyTorch actor 의 출력) 와 numpy 경로가 같아야 함."""
        model = FASTSAC.load_model(checkpoint)
        assert model.golden_max_diff < deploy.GOLDEN_TOL

    def _contract_only(self, tmp_path, name, edit):
        """계약만 고쳐 쓰고 가중치는 원래 파일을 가리킴 (50MB 를 복사하지 않음)."""
        src = POLICIES / name
        dst = tmp_path / name
        dst.mkdir()
        for pt in src.glob("*.pt"):
            (dst / pt.name).symlink_to(pt)
        c = json.loads((src / deploy.CONTRACT_NAME).read_text())
        edit(c)
        (dst / deploy.CONTRACT_NAME).write_text(json.dumps(c))
        return dst

    def test_an_unknown_format_is_refused_when_the_contract_is_read(self, tmp_path):
        """읽을 로더가 없으면 CAN 을 열기 전, 계약을 읽을 때 멈춤."""
        def edit(c):
            c["checkpoints"]["kpkd09to11"]["format"] = "ppo_v9"
        with pytest.raises(deploy.ContractError, match="format 'ppo_v9'"):
            deploy.load(self._contract_only(tmp_path, "fastsac_walk", edit))

    def test_a_fast_sac_file_read_as_rsl_rl_is_refused(self, tmp_path):
        """format 을 빼먹으면 rsl_rl 로더가 읽다가 멈춤 -- 엉뚱한 계산으로 넘어가지 않음."""
        def edit(c):
            del c["checkpoints"]["kpkd09to11"]["format"]
        folder = self._contract_only(tmp_path, "fastsac_walk", edit)
        with pytest.raises(ValueError, match="mlp"):
            deploy.load(folder).load_model("kpkd09to11")

    def test_contracts_without_format_still_use_rsl_rl(self):
        for policy in (WALK, STAIRS, SQUAT, NEWWALK):
            assert all("format" not in c for c in policy.checkpoints.values())
            policy.load_model()

    def _copy(self, tmp_path, name):
        dst = tmp_path / name
        shutil.copytree(POLICIES / name, dst)
        return dst

    def test_a_changed_weights_file_is_refused(self, tmp_path):
        folder = self._copy(tmp_path, "walk")
        # 기본 체크포인트가 쓰는 파일을 건드려야 함. 이름을 적어 두면 기본이 다른
        # 체크포인트로 옮겼을 때 안 읽는 파일을 망가뜨리고 지나감.
        pt = folder / WALK.checkpoints[WALK.default_checkpoint]["pt"]
        pt.write_bytes(pt.read_bytes() + b"\0")
        with pytest.raises(deploy.ContractError, match="sha256"):
            deploy.load(folder).load_model()

    def test_stairs_matches_the_release_golden(self):
        """`policy.onnx` 로 만든 참조 입출력과 numpy 경로가 같아야 함."""
        model = STAIRS.load_model()
        assert model.golden_max_diff < deploy.GOLDEN_TOL

    def test_a_wrong_golden_is_refused(self, tmp_path):
        folder = self._copy(tmp_path, "squat")
        path = folder / deploy.CONTRACT_NAME
        c = json.loads(path.read_text())
        c["checkpoints"]["5000"]["golden"]["actions"][0][0] += 0.1
        path.write_text(json.dumps(c))
        with pytest.raises(deploy.ContractError, match="참조 입출력"):
            deploy.load(folder).load_model("5000")

    def test_an_unknown_observation_is_refused(self, tmp_path):
        """모르는 칸을 0 으로 채우지 않고 멈춤."""
        folder = self._copy(tmp_path, "walk")
        path = folder / deploy.CONTRACT_NAME
        c = json.loads(path.read_text())
        c["observations"][0]["func"] = "foot_contact"
        path.write_text(json.dumps(c))
        with pytest.raises(deploy.ContractError, match="모르는 관찰 항목"):
            deploy.load(folder)


# ===========================================================================
# 한 주기
# ===========================================================================
class TestStep:
    def test_zero_action_gives_the_default_pose(self):
        targets = SQUAT.joint_targets([0.0] * 12)
        for j, v in SQUAT.default_pose_deg.items():
            assert targets[j] == pytest.approx(v)

    def test_targets_are_clipped(self):
        targets = SQUAT.joint_targets([100.0] * 12)
        assert targets["right_leg/ankle_a"] == pytest.approx(math.degrees(0.95))

    def test_first_cycle_fills_history_with_the_current_pose(self):
        """`q(t-1) = q(t)` -- 학습의 리셋과 같음."""
        seen = []
        runner = SQUAT.runner(lambda v: seen.append(v) or np.zeros(12))
        runner.step(at_pose(SQUAT, 1.0), FakeImu().read())
        v = seen[0]
        assert v[6:18] == pytest.approx(v[18:30])
        assert v[18] == pytest.approx(math.radians(1.0), abs=1e-6)

    def test_second_cycle_shifts_history(self):
        seen = []
        runner = SQUAT.runner(lambda v: seen.append(v) or np.zeros(12))
        runner.step(at_pose(SQUAT, 1.0), FakeImu().read())
        runner.step(at_pose(SQUAT, 2.0), FakeImu().read())
        v = seen[1]
        assert v[6] == pytest.approx(math.radians(1.0), abs=1e-6)
        assert v[18] == pytest.approx(math.radians(2.0), abs=1e-6)

    def test_last_action_is_fed_back_raw(self):
        seen = []
        runner = SQUAT.runner(lambda v: seen.append(v) or np.full(12, 9.0))
        runner.step(at_pose(SQUAT), FakeImu().read())
        runner.step(at_pose(SQUAT), FakeImu().read())
        assert seen[0][30:42] == pytest.approx(np.zeros(12))
        assert seen[1][30:42] == pytest.approx(np.full(12, 9.0))   # 자르기 전 값

    def test_gyro_goes_in_as_radians(self):
        seen = []
        runner = SQUAT.runner(lambda v: seen.append(v) or np.zeros(12))
        imu = ImuState(gyro_dps=(180.0, 0.0, 0.0), gravity=(0.0, 0.0, -1.0))
        runner.step(at_pose(SQUAT), imu)
        assert seen[0][0] == pytest.approx(math.pi, abs=1e-5)
        assert seen[0][3:6] == pytest.approx([0.0, 0.0, -1.0])


# ===========================================================================
# 명령
# ===========================================================================
class TestCommands:
    def test_h_star_ramps_at_the_max_rate(self):
        cmds = deploy.Commands(SQUAT.commands.values(), {"h_star": 0.80})
        assert cmds.values["h_star"] == pytest.approx(0.8914)
        cmds.step(0.02)
        assert cmds.values["h_star"] == pytest.approx(0.8914 - 0.002)
        for _ in range(100):
            cmds.step(0.02)
        assert cmds.values["h_star"] == pytest.approx(0.80)

    def test_h_star_reaches_the_observation(self):
        seen = []
        cmds = deploy.Commands(SQUAT.commands.values(), {"h_star": 0.80})
        runner = SQUAT.runner(lambda v: seen.append(v) or np.zeros(12), commands=cmds)
        runner.step(at_pose(SQUAT), FakeImu().read())
        assert seen[0][42] == pytest.approx(0.8914 - 0.002)

    def test_h_star_is_clipped_into_the_training_range(self):
        seen = []
        cmds = deploy.Commands(SQUAT.commands.values())
        cmds.values["h_star"] = cmds.targets["h_star"] = 0.5
        runner = SQUAT.runner(lambda v: seen.append(v) or np.zeros(12), commands=cmds)
        runner.step(at_pose(SQUAT), FakeImu().read())
        assert seen[0][42] == pytest.approx(0.65)

    def test_velocity_commands_apply_at_once(self):
        cmds = deploy.Commands(WALK.commands.values(), {"vx": 0.5})
        assert cmds.step(0.02) == {"vx": 0.5, "wz": 0.0}

    def test_unknown_command_is_refused(self):
        with pytest.raises(deploy.ContractError, match="이 정책에 없는 명령"):
            deploy.Commands(WALK.commands.values(), {"h_star": 0.8})
