"""SuperMimic 모션 추종 꾸러미 -- 릴리스의 `tracking_runner.py` 를 그대로 부름.

    from huphy.control import tracking
    t = tracking.load("config/policies/supermimic_track3", "C02")
    t.start_pose_deg                     # 여기로 옮긴 뒤
    t.reset(quat_wxyz)                   # 시작 자세 유지 (hold_start)
    targets = t.step(observation, gyro_rad_s, quat_wxyz)   # 20ms 마다 한 번
    t.start()                            # 다음 step 부터 클립 재생 (play)

## 왜 `deploy.py` 를 안 쓰는가

`deploy.load` 가 읽는 계약(관찰 칸 목록 + `.pt`)과 입력이 다름. 이 정책은

    obs_hist  최근 10주기 관찰 (10 x 66)
    goal      앞으로 올 기준 프레임 10개 (630)
    자세      쿼터니언 전체 (w, x, y, z). 중력 방향만으로는 모자람

을 받고, 가중치는 ONNX 하나임 (정규화가 안에 들어 있음). 관찰·목표를 만드는 코드는
릴리스가 `tracking_runner.py` 로 같이 줌 -- **그 파일을 고치지 않고 그대로 불러 씀.**
다시 짜면 학습 쪽과 같은지를 처음부터 다시 맞춰야 함. 릴리스는 이 파일과 ONNX 로
학습 코드와 같은지를 확인해 둠 (꾸러미 `RELEASE_README.md` 5-1).

여기서 하는 일은 세 가지뿐임.

    1. 꾸러미 확인  실행에 쓰는 파일의 sha256 을 `SHA256SUMS.txt` 와 맞춰 봄.
                   `tracking_runner.py` 는 **코드라서** 다르면 불러오지 않음
    2. 자가 점검    네트워크를 저장된 입출력 16쌍과 비교 (`self_test`, 허용 1e-4)
    3. 단위·이름    huphy 관찰(도, `right_leg/hip_pitch`) <-> 러너(rad, `R_hip_pitch_joint`)

## 관절 이름과 부호

이름은 계약의 `motors.<관절>.huphy_motor` 를 씀. `deploy.robot_name` 과 같은지
확인함 -- 다르면 멈춤. 각도는 변환 없이 도 <-> rad 만 함. 다른 정책들과 같이
**로봇 관절각 = MJCF 관절각** 임 (`deploy.joint_targets` 가 기본자세 + 배율 x 행동을
그대로 도로 바꿔 냄).

## onnxruntime

이 정책만 씀. `pip install onnxruntime` (꾸러미 `requirements.txt`). 없으면 불러올
때 `TrackingError` 로 멈춤 -- 다른 정책은 영향 없음.
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Sequence

import numpy as np

from . import deploy

CONTRACT = "deploy_contract.json"
RUNNER = "tracking_runner.py"
SUMS = "SHA256SUMS.txt"
SELFTEST = "policy_selftest.npz"
SELFTEST_TOL = 1e-4
"""릴리스 `self_test` 의 기본 허용치와 같음."""

END_HOLDS = ("first_pose", "last_pose")
"""클립이 끝난 뒤. 기본은 `first_pose` -- A08·B03 은 걷는 도중에 끝나서
`last_pose` 로 두면 A08 이 50판 중 8판 넘어짐 (`RELEASE_README.md` 5-3)."""


class TrackingError(ValueError):
    """꾸러미를 못 씀. 이유가 메시지에 있음."""


def is_package(folder: Path) -> bool:
    """SuperMimic 꾸러미인가. 계약에 `motions` 와 `policy.onnx` 가 있고 러너가 있으면."""
    folder = Path(folder)
    path = folder / CONTRACT
    if not path.is_file() or not (folder / RUNNER).is_file():
        return False
    try:
        c = json.loads(path.read_text())
    except (OSError, ValueError):
        return False
    return isinstance(c.get("motions"), dict) and "onnx" in c.get("policy", {})


class Commandless:
    """조작 노드(패드)가 보는 모양. 이름과 **빈 명령 칸**만 있음.

    `gamepad_node` 는 `deploy.load` 결과에서 `name` 과 `commands` 만 씀. 이 꾸러미는
    `deploy.load` 로 못 읽으므로 같은 두 칸을 여기서 줌 -- 명령이 없으니 버튼만 쓰는
    패드가 됨 (`motion545` 와 같음).
    """

    def __init__(self, folder: Path) -> None:
        contract(folder)
        self.name = Path(folder).name
        self.commands: Dict[str, Any] = {}


def contract(folder: Path) -> Dict[str, Any]:
    folder = Path(folder)
    if not is_package(folder):
        raise TrackingError(f"{folder}: SuperMimic 꾸러미가 아님 ({CONTRACT} 의 motions·policy.onnx, {RUNNER})")
    return json.loads((folder / CONTRACT).read_text())


def motion_names(folder: Path) -> List[str]:
    """꾸러미에 든 모션 이름. 계약 순서 그대로 (A08, C02, B03)."""
    return list(contract(folder)["motions"])


def runtime_files(c: Mapping[str, Any]) -> List[str]:
    """실행에 쓰는 파일. 이것만 sha256 을 맞춤 -- 기록·영상 등은 없어도 됨."""
    return [CONTRACT, RUNNER, c["policy"]["onnx"], c["linkage_table"]["file"], SELFTEST,
            *(m["file"] for m in c["motions"].values())]


def verify(folder: Path) -> Dict[str, str]:
    """실행에 쓰는 파일의 sha256 이 `SHA256SUMS.txt` 와 맞는지. 맞으면 {파일: sha256}.

    `SHA256SUMS.txt` 는 앞 16자리만 적혀 있음 (릴리스가 그렇게 냄).
    """
    folder = Path(folder)
    c = contract(folder)
    try:
        lines = (folder / SUMS).read_text().splitlines()
    except OSError as e:
        raise TrackingError(f"{folder}: {SUMS} 를 못 읽음 ({e})") from e
    sums = {}
    for line in lines:
        parts = line.split()
        if len(parts) == 2:
            sums[parts[1]] = parts[0]
    out: Dict[str, str] = {}
    for name in runtime_files(c):
        if name not in sums:
            raise TrackingError(f"{folder}: {SUMS} 에 {name} 이 없음")
        path = folder / name
        if not path.is_file():
            raise TrackingError(f"{folder}: {name} 이 없음")
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        if not digest.startswith(sums[name]):
            raise TrackingError(
                f"{folder}: {name} 의 sha256 {digest[:16]} 이 {SUMS} 의 {sums[name]} 과 다름. "
                f"릴리스에서 다시 받을 것")
        out[name] = digest
    return out


def _import_runner(folder: Path):
    """꾸러미의 `tracking_runner.py` 를 모듈로. 꾸러미마다 따로 불러옴."""
    path = (Path(folder) / RUNNER).resolve()
    key = hashlib.sha256(str(path).encode()).hexdigest()[:12]
    spec = importlib.util.spec_from_file_location(f"huphy_tracking_runner_{key}", path)
    if spec is None or spec.loader is None:
        raise TrackingError(f"{path} 를 못 불러옴")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def obs_names(c: Mapping[str, Any]) -> List[str]:
    """관찰 66칸의 이름. 기록 열 이름으로 씀 (`PolicyInfo.obs_names`)."""
    joints = list(c["joint_names_24"])
    out: List[str] = []
    for term in c["observation"]["layout"]:
        lo, hi = term["slice"]
        n = hi - lo
        if n == len(joints):
            out += [f"{term['name']}.{j}" for j in joints]
        elif n == 3:
            out += [f"{term['name']}.{a}" for a in "xyz"]
        elif n == len(c["motor_joint_names_12"]):
            out += [f"{term['name']}.{j}" for j in c["motor_joint_names_12"]]
        else:
            out += [f"{term['name']}[{i}]" for i in range(n)]
    if len(out) != int(c["observation"]["dim"]):
        raise TrackingError(f"관찰 칸 이름이 {len(out)}개인데 dim 은 {c['observation']['dim']}")
    return out


class Tracker:
    """한 모션을 돌리는 동안의 상태. 릴리스 `TrackingPolicy` 하나를 감쌈."""

    def __init__(self, folder: Path, motion: str, *, clip_margin_deg: float = 0.0,
                 end_hold: str = "first_pose") -> None:
        folder = Path(folder)
        c = contract(folder)
        if motion not in c["motions"]:
            raise TrackingError(f"모션 {motion!r} 이 없음. 있는 것: {list(c['motions'])}")
        if end_hold not in END_HOLDS:
            raise TrackingError(f"end_hold 는 {END_HOLDS} 중 하나 (받은 값 {end_hold!r})")
        if clip_margin_deg < 0:
            raise TrackingError(f"clip_margin_deg 는 0 이상 (받은 값 {clip_margin_deg})")
        self.folder = folder
        self.contract = c
        self.name = folder.name
        self.motion = motion
        self.end_hold = end_hold
        self.sha256 = verify(folder)
        runner = _import_runner(folder)
        try:
            self.policy = runner.TrackingPolicy.from_files(
                folder, motion, clip_margin_deg=float(clip_margin_deg), end_hold=end_hold)
        except ImportError as e:
            raise TrackingError(
                f"onnxruntime 이 없음 ({e}). pip install onnxruntime -- "
                f"이 꾸러미만 씀 ({folder / 'requirements.txt'})") from e
        try:
            self.selftest_error = float(self.policy.self_test(folder, tolerance=SELFTEST_TOL))
        except RuntimeError as e:
            raise TrackingError(f"{self.name}: {e}") from e

        self.mjcf_order: List[str] = list(self.policy.motor_names)
        self.order: List[str] = []
        """huphy 이름 (`right_leg/hip_pitch`). 러너의 모터 순서와 같음."""
        for joint in self.mjcf_order:
            given = c["motors"][joint]["huphy_motor"]
            expected = deploy.robot_name(joint)
            if given != expected:
                raise TrackingError(
                    f"{joint}: 계약의 huphy_motor {given!r} 가 {expected!r} 와 다름")
            self.order.append(given)
        self.obs_names = obs_names(c)
        self.hz = float(c["control"]["rate_hz"])

    # ---- 단계 -------------------------------------------------------------
    @property
    def phase(self) -> str:
        """`not_reset` / `hold_start` / `play` / `hold_end` (릴리스 그대로)."""
        return str(self.policy.phase)

    @property
    def frame(self) -> int:
        return int(self.policy.frame)

    @property
    def frames(self) -> int:
        return int(self.policy.num_frames)

    @property
    def duration_s(self) -> float:
        return float(self.policy.duration_s)

    @property
    def outside_linkage_table(self) -> int:
        """크랭크각이 링키지 표 밖이었던 주기 수. 0 보다 크면 멈출 것 (릴리스 6절)."""
        return int(self.policy.outside_linkage_table)

    @property
    def clipped_targets(self) -> int:
        """목표각이 `target_clip_rad` 에 잘린 주기 수."""
        return int(self.policy.clipped_targets)

    @property
    def start_pose_deg(self) -> Dict[str, float]:
        """클립 첫 프레임의 모터 각도 (huphy 이름, 도). `reset` 전에 여기로 옮김."""
        pose = self.policy.start_pose
        return {h: math.degrees(pose[m]) for h, m in zip(self.order, self.mjcf_order)}

    def reset(self, quat_wxyz: Sequence[float]) -> None:
        """시작 자세 유지(`hold_start`) 로. 지금 요(yaw) 가 클립의 시작 방향이 됨."""
        self.policy.reset(_quat(quat_wxyz))

    def start(self) -> None:
        """다음 `step` 부터 클립 재생. `hold_start` 에서만."""
        self.policy.start()

    # ---- 한 주기 ------------------------------------------------------------
    def step(self, observation: Mapping[str, Any], gyro_rad_s: Sequence[float],
             quat_wxyz: Sequence[float]) -> Dict[str, float]:
        """목표각 (huphy 이름, 도). **한 주기에 한 번만** -- 안에서 프레임이 나아감.

        `observation` 은 `{관절}.pos`(도), `{관절}.vel`(도/초). 없는 칸이 있으면
        0 으로 채우지 않고 멈춤 -- 속도가 0 으로 들어가면 정책은 서 있는 것으로 봄.
        """
        pos: Dict[str, float] = {}
        vel: Dict[str, float] = {}
        for h, m in zip(self.order, self.mjcf_order):
            try:
                pos[m] = math.radians(float(observation[f"{h}.pos"]))
                vel[m] = math.radians(float(observation[f"{h}.vel"]))
            except KeyError as e:
                raise ValueError(f"관찰에 {e.args[0]} 이 없음") from e
        gyro = [float(v) for v in gyro_rad_s]
        if len(gyro) != 3 or not all(math.isfinite(v) for v in gyro):
            raise ValueError(f"자이로가 3개의 유한값이 아님: {gyro}")
        out = self.policy.inference(gyro, _quat(quat_wxyz), pos, vel)
        return {h: math.degrees(out[m]) for h, m in zip(self.order, self.mjcf_order)}

    @property
    def last_obs(self) -> Optional[np.ndarray]:
        """직전 주기의 관찰 66칸 (이력의 마지막 줄)."""
        return getattr(self.policy, "last_obs", None)

    @property
    def last_action(self) -> np.ndarray:
        """직전 네트워크 출력 12개 (배율 곱하기 전)."""
        return np.asarray(self.policy.last_raw_action, dtype=float)


def _quat(q: Sequence[float]) -> np.ndarray:
    a = np.asarray([float(v) for v in q], dtype=np.float64)
    if a.shape != (4,) or not np.all(np.isfinite(a)) or np.linalg.norm(a) < 0.5:
        raise ValueError(f"쿼터니언 (w, x, y, z) 이 아님: {list(a)}")
    return a


def load(folder: Path, motion: str, *, clip_margin_deg: float = 0.0,
         end_hold: str = "first_pose") -> Tracker:
    return Tracker(Path(folder), motion, clip_margin_deg=clip_margin_deg, end_hold=end_hold)
