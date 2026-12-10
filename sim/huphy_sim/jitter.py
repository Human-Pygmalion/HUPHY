"""초기조건과 외란을 seed 하나로 뽑아 시뮬에 넣음. **실험용임.**

    python3 sim/rollout.py --policy walk --cmd vx=0.5 --seed 3 --jitter

시뮬레이터 자체에는 난수가 없음 -- 같은 명령으로 두 번 돌리면 토크 칸까지 같음
(`t` 열만 벽시계라 다름). 그래서 "여러 실험 데이터" 를 뽑으려면 초기조건을
밖에서 흔들어 줘야 함. 그 자리가 이 파일임.

## 값은 학습 때 쓴 것을 그대로 씀

범위를 새로 정하지 않고 `env.yaml` 의 DR 값을 옮겨 적었음. 그 안이면 두 정책 다
"학습에서 본 조건" 이라 비교가 공정하고, 벗어나면 외삽 비교가 됨. `walk` 과
`newwalk` 의 DR 은 숫자까지 같아서 한쪽에 유리할 일이 없음.

학습 쪽 함수와 짝은 이렇게 맞춰 둠:

    reset_robot_joints  (mjlab)          -> JOINT_OFFSET_RAD
    reset_hip_spread    (pygmalion_mjlab)-> SPREAD_RAD, SPREAD_PROB
    reset_base          (mjlab)          -> DROP_M, BASE_VEL
    torso_push          (pygmalion_mjlab)-> PUSH_N, PUSH_DUR_S, PUSH_COOLDOWN_S

**몸통 x·y·yaw 는 안 흔듦.** 학습에서는 ±0.5 m, ±pi 로 흔들지만 여기는 평지이고
명령이 몸통 기준이라 평행이동·회전에 결과가 불변임 -- 돌려도 같은 데이터가 나옴.

## 항목마다 난수열을 따로 둠

`Random(f"...:{seed}:joints")` 처럼 항목 이름을 seed 에 붙여 열을 나눔. 하나의
열에서 차례로 뽑으면 `--no-...` 로 한 항목을 끄는 순간 **뒤의 항목 값이 전부
바뀜**. 그러면 "같은 seed 인데 밀기만 추가" 라는 비교가 성립하지 않음.

문자열로 seed 를 주는 것은 `random` 이 문자열을 sha512 로 받기 때문임. 튜플을
주면 `hash()` 를 거쳐 `PYTHONHASHSEED` 에 따라 값이 달라져 재현이 깨짐.

## 표본값은 `run` 에 적음

관절 12개 + 벌림 2개 + 낙하 + 속도 3개라 파일 이름에 다 못 넣음. 이름에는
`s3_jit` 처럼 seed 와 켠 항목만 넣고, 뽑힌 값은 `drawn()` 으로 첫 줄에 적음.
seed 와 이 파일이 있으면 값은 다시 만들 수 있지만, 기록만 보고 알 수 있어야 함.
"""

from __future__ import annotations

import math
import random
from typing import Dict, Mapping, Optional, Tuple

JOINT_OFFSET_RAD = (-0.05, 0.05)
"""관절 시작각에 더하는 값 (rad). 2.9도. `reset_robot_joints` 의 position_range."""

SPREAD_RAD = (-0.10, 0.06)
SPREAD_PROB = 0.5
"""hip_roll 벌림 (rad) 과 걸릴 확률. 두 다리를 **독립으로** 뽑고 왼쪽에 -1 을 곱함.

학습 쪽(`add_hip_roll_reset_spread`)이 `(n, 2)` 로 뽑아 `spread[:, 1] *= -1` 을
하고, 관절 순서가 `(R_hip_roll, L_hip_roll)` 임. 확률은 다리마다가 아니라
**실행마다** 한 번 걸림 -- 걸리면 양쪽 다, 안 걸리면 양쪽 다 0.
"""

DROP_M = (0.01, 0.05)
"""바닥에 맞춘 높이에 **더하는** 값 (m). `reset_base` 의 pose_range.z.

z 를 직접 쓰면 안 됨 -- `SimWorld._place_on_ground` 가 접촉이 생기는 높이를
이분법으로 다시 잡으므로 덮어써짐. 학습 쪽도 기준 높이에 더하는 값임
(`use_default_offset`).
"""

BASE_VEL = (-0.2, 0.2)
"""몸통 초기속도 x·y (m/s) 와 yaw (rad/s). `reset_base` 의 velocity_range."""

PUSH_N = (0.0, 100.0)
PUSH_DUR_S = (0.1, 0.2)
PUSH_COOLDOWN_S = (2.0, 10.0)
"""달리는 중 몸통 밀기. 세기(N), 미는 시간(s), 다음 밀기까지(s). `torso_push`.

방향은 수평 전방위 (0~2pi) 에서 균등하게 뽑음. **세계 좌표임** -- 학습 쪽
`write_external_wrench_to_sim` 과 같은 자리(`data.xfrc_applied`)에 씀.

첫 밀기도 쿨다운을 먼저 뽑고 기다린 뒤에 옴 (학습 쪽 `reset` 과 같음). 그래서
20초 런에서 밀기는 보통 2~6번임.
"""

OFFSET_MOTORS = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_a", "ankle_b")
"""시작각을 흔드는 관절. 학습 쪽 `.*_hip_.*|.*_knee|.*_crank_[AB]` 와 같은 것임.

`ankle_a`/`ankle_b` 가 MJCF 의 `crank_A`/`crank_B` 임. 막대·발목 같은 종속
관절은 **안 건드림** -- `default_qpos` 가 이 값들로 다시 풀어 줌. 종속 관절에
직접 손대면 `<connect>` 가 첫 스텝에 로봇을 잡아 흔듦.
"""

SIDE_SIGN = {"right_leg": +1.0, "left_leg": -1.0}
"""벌림을 더할 때 왼쪽에 곱하는 부호. 위 `SPREAD_RAD` 설명 참고."""

BASE_BODY = "base_link"


def _stream(seed: int, what: str) -> random.Random:
    return random.Random(f"huphy-jitter:{int(seed)}:{what}")


class Jitter:
    """seed 하나에서 초기조건과 외란을 뽑아 들고 있는 것.

        j = Jitter(3, joints=True, spread=True, drop=True, vel=True)
        world.reset(default_qpos(j.pose(policy.default_pose())))
        j.start(world)                      # 낙하 높이와 초기속도
        ...
        j.push(world, world.cycle_s)        # 주기마다

    항목을 끄면 그 항목만 0 이 되고 다른 항목 값은 **그대로임**.
    """

    def __init__(
        self,
        seed: int,
        *,
        joints: bool = False,
        spread: bool = False,
        drop: bool = False,
        vel: bool = False,
        push: bool = False,
    ) -> None:
        self.seed = int(seed)
        self.joints = bool(joints)
        self.spread = bool(spread)
        self.drop = bool(drop)
        self.vel = bool(vel)
        self.pushing = bool(push)

        # **전부 미리 뽑아 둠.** 켠 항목만 쓰지만, 뽑는 것 자체는 다 해 둬야
        # 항목을 켜고 끌 때 열이 흔들리지 않음 (열을 나눠 둬서 사실 흔들리지
        # 않지만, 값을 `drawn()` 으로 다 적으려면 어차피 다 필요함).
        r = _stream(self.seed, "joints")
        self._offset = {
            f"{side}/{motor}": r.uniform(*JOINT_OFFSET_RAD)
            for side in ("right_leg", "left_leg")
            for motor in OFFSET_MOTORS
        }
        r = _stream(self.seed, "spread")
        hit = r.random() < SPREAD_PROB
        self._spread = {
            side: (r.uniform(*SPREAD_RAD) if hit else 0.0) * SIDE_SIGN[side]
            for side in ("right_leg", "left_leg")
        }
        self._drop = _stream(self.seed, "drop").uniform(*DROP_M)
        r = _stream(self.seed, "vel")
        self._vel = tuple(r.uniform(*BASE_VEL) for _ in range(3))   # x, y, yaw

        self._push_r = _stream(self.seed, "push")
        self._wait = self._push_r.uniform(*PUSH_COOLDOWN_S)
        self._left = 0.0
        self._force: Optional[Tuple[float, float]] = None
        self.pushes: list = []

    # ---- 거는 자리 --------------------------------------------------------
    def pose(self, pose_deg: Mapping[str, float]) -> Dict[str, float]:
        """기준자세(도)에 시작각 교란과 벌림을 더한 것. `default_qpos` 에 넘길 것.

        교란값은 rad 이고 자세는 도임. 변환은 `math.degrees` 하나뿐 -- 교정
        부호가 전부 1.0 이라 교정공간 각도의 방향이 MJCF 와 같음.
        """
        out = {k: float(v) for k, v in pose_deg.items()}
        for key, value in out.items():
            side, _, motor = key.partition("/")
            add = 0.0
            if self.joints and motor in OFFSET_MOTORS:
                add += self._offset.get(key, 0.0)
            if self.spread and motor == "hip_roll":
                add += self._spread.get(side, 0.0)
            if add:
                out[key] = value + math.degrees(add)
        return out

    def start(self, world) -> None:
        """낙하 높이와 몸통 초기속도. **`world.reset(...)` 바로 뒤에 부를 것.**

        `reset` 이 `qvel` 을 0 으로 지우므로 그 전에 쓰면 사라짐. `world.frozen`
        인 동안은 물리를 굴리지 않으므로, 여기 쓴 속도는 정책 첫 주기까지 살아
        있음.
        """
        if self.drop:
            world.data.qpos[2] = float(world.data.qpos[2]) + self._drop
        if self.vel:
            vx, vy, wz = self._vel
            world.data.qvel[0] = vx
            world.data.qvel[1] = vy
            world.data.qvel[5] = wz
        if self.drop or self.vel:
            world._mujoco.mj_forward(world.model, world.data)

    def push(self, world, dt: float) -> None:
        """주기마다 부름. 밀고 있으면 힘을 유지하고, 시간이 다 되면 끊음.

        학습 쪽 상태 기계와 같은 순서임: 미는 중이면 남은 시간을 깎고, 끝나면
        힘을 0 으로 쓰고 쿨다운을 새로 뽑음. 아니면 쿨다운을 깎고, 0 이 되면
        세기·방향·시간을 뽑아 힘을 씀.
        """
        if not self.pushing:
            return
        body = self._body(world)
        if self._force is not None:
            self._left -= dt
            if self._left > 0.0:
                return
            world.data.xfrc_applied[body, :3] = 0.0
            self._force = None
            self._wait = self._push_r.uniform(*PUSH_COOLDOWN_S)
            return
        self._wait -= dt
        if self._wait > 0.0:
            return
        magnitude = self._push_r.uniform(*PUSH_N)
        angle = self._push_r.uniform(0.0, 2.0 * math.pi)
        self._left = self._push_r.uniform(*PUSH_DUR_S)
        fx = magnitude * math.cos(angle)
        fy = magnitude * math.sin(angle)
        self._force = (fx, fy)
        world.data.xfrc_applied[body, :3] = (fx, fy, 0.0)
        self.pushes.append({
            "at": round(float(world.sim_time_s), 3),
            "n": round(magnitude, 1),
            "deg": round(math.degrees(angle), 1),
            "s": round(self._left, 3),
        })

    def _body(self, world) -> int:
        mujoco = world._mujoco
        bid = mujoco.mj_name2id(world.model, mujoco.mjtObj.mjOBJ_BODY, BASE_BODY)
        if bid < 0:
            raise KeyError(f"MJCF 에 몸통 {BASE_BODY!r} 이 없음")
        return bid

    # ---- 기록 -------------------------------------------------------------
    def on(self) -> bool:
        return bool(self.joints or self.spread or self.drop or self.vel
                    or self.pushing)

    def tags(self) -> Dict[str, object]:
        """파일 이름에 붙일 조각. `run_name.tags(extra=...)` 에 넘길 것."""
        if not self.on():
            return {}
        out: Dict[str, object] = {"s": self.seed}
        if self.joints or self.spread or self.drop or self.vel:
            out["jit"] = True
        if self.pushing:
            out["push"] = True
        return out

    def drawn(self) -> Optional[Dict[str, object]]:
        """`run` 에 적을 표본값. 켠 항목만 적음 -- 끈 항목은 안 쓴 값임."""
        if not self.on():
            return None
        out: Dict[str, object] = {"seed": self.seed}
        if self.joints:
            out["joint_offset_rad"] = {
                k: round(v, 5) for k, v in self._offset.items()
            }
        if self.spread:
            out["hip_spread_rad"] = {
                k: round(v, 5) for k, v in self._spread.items()
            }
        if self.drop:
            out["drop_m"] = round(self._drop, 5)
        if self.vel:
            out["base_vel"] = [round(v, 5) for v in self._vel]
        if self.pushing:
            out["push"] = self.pushes      # 끝난 뒤에 읽으므로 전부 들어감
        return out
