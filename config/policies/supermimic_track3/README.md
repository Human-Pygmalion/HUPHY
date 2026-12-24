# supermimic_track3 — SuperMimic 모션 추종 (A08 · C02 · B03)

정책 하나가 꾸러미에 든 **모션 셋 중 하나**를 따라 움직임. 사람이 줄 명령값은 없음.
**실물에서 돌려 본 적 없음** -- 아래 수치는 모두 릴리스 쪽 시뮬레이션 결과임.

ROS 에서만 돌림 (`tracking_node`). `huphy-run`·`sim/rollout.py` 는 이 꾸러미를 받으면
`ContractError` 로 멈춤 -- 계약 형식이 다른 정책들과 다름 (3절).

```bash
pip install onnxruntime        # 이 꾸러미만 씀 (requirements.txt)
ros2 launch huphy_ros tracking.launch.py \
  policy:=$HOME/HUPHY/config/policies/supermimic_track3 motion:=C02
```

릴리스가 쓴 설명서 원본은 [RELEASE_README.md](RELEASE_README.md). 모터 전원을 넣기 전에
그 6절(절차)과 8절(열린 항목)을 읽을 것.

---

## 1. 출처

| 항목 | 값 |
|---|---|
| 저장소 | HuphyChan-dev, 브랜치 `generalized-union-dr` |
| 폴더 | `deploy_asset/pyg_t1206_supermimic_track3_20261214` |
| 올라온 커밋 | `5285583b` (2026-12-14). 옮길 때 브랜치 끝 `79fbf9a7` 까지 바뀐 것 없음 |
| 학습 | SuperMimic, 런 `pyg_t1206_bones80_supermimic_torsopush_1024_gpu1`, 50,000 회차 |
| 학습 모션 | BONES-SEED 80개 클립을 t1206 에 리타게팅. 이 꾸러미의 셋은 그중 일부 |
| 로봇 모델 | `Pygmalion_LegsOnly_Measured_TorsoRigid_capfoot_t1206_loop.xml`, 40.057 kg. 몸통(9.981 kg)이 관절 없이 골반에 고정됨. `fastsac_walk` 과 같은 모델 |

릴리스 파일은 **고치지 않고** 옮김. 안 옮긴 것: `tools/`(학습 서버용), `checks/`(릴리스
5절 표의 원본 JSON), `videos/`(저장소에 실제 파일이 없고 LFS 포인터만 있음).

## 2. 모션 셋

`motion:=` 으로 고름. **정책 파일은 하나이고 바뀌는 것은 `motions/` 파일뿐임.**

| `motion:=` | 원본 클립 | 동작 | 길이 | 필요한 빈 공간 |
|---|---|---|---|---|
| `C02` | `idle_one_foot_left_003__A034` | 제자리, 왼발 지지 | 17.40 s (871프레임) | 거의 제자리 (앞뒤 −0.06 ~ +0.03 m, 좌우 ±0.12 m) |
| `A08` | `walk_forward_start_002__A022` | 서 있다가 앞으로 걷기 시작 | 3.26 s (164프레임) | 앞으로 3.5 m. 2.77 m 를 가고 **걷는 도중(0.78 m/s)에 끝남** |
| `B03` | `walk_arc_cw_start_002__A055` | 오른쪽으로 호를 그리며 걷기 | 5.86 s (294프레임) | 앞·오른쪽 각 3.5 m. 방향 −126°, **걷는 도중(1.01 m/s)에 끝남** |

- **순서는 C02 → A08 → B03** (릴리스 권장).
- `motion:=` 에 **기본값이 없음.** 안 주면 노드가 목록을 내고 멈춤 -- 걷는 모션이
  실수로 뜨지 않게 함.
- 모션마다 시작 자세가 다름 (`deploy_contract.json` 의 `motions.<이름>.start_pose_rad`).
  `approach` 가 그 자세로 보냄.

## 3. 다른 정책들과 다른 점

| | 다른 정책 (`walk` ~ `motion399`) | 이 꾸러미 |
|---|---|---|
| 읽는 코드 | `control/deploy.py` | 릴리스 `tracking_runner.py` 를 그대로 (`control/tracking.py` 가 감쌈) |
| 가중치 | `.pt` (`rsl_rl`·`fast_sac` 로더) | `policy.onnx` 하나. 정규화가 안에 있음. **onnxruntime 필요** |
| 입력 | 관찰 한 줄 | 최근 10주기 관찰 (10 × 66) + 앞으로 올 기준 프레임 10개 (630) |
| 자세 | 중력 방향 (`/huphy/gravity`) | **쿼터니언 전체** (w, x, y, z) (`/huphy/imu` 의 `orientation`) |
| 관절 속도 | `motion545`·`motion399` 만 | 씀 (24칸) |
| 수동 관절 12개 | `kinematics/mjcf_loop.py` 로 풂 | 꾸러미 `linkage_table.npz` 표에서 읽음 (크랭크각 2개 → 6개, 다리마다) |
| ROS 노드 | `policy_node` / `motion_node` | `tracking_node` |

한 주기 관찰 66칸 = 관절 각도 − 기본 자세 24, 관절 각속도 24, 자이로 3, 몸 좌표의
중력 방향 3, 직전 네트워크 출력 12. 목표각 = 기본 자세 + 0.25 × 출력, 그 뒤
`target_clip_rad` 로 자름. 50 Hz.

**쿼터니언:** EBIMU 드라이버가 센서의 `(z, y, x, w)` 를 도면 축 `(w, x, y, z)` 로 바꿔
두고 있었고, `control_node` 가 그것을 `/huphy/imu` 의 `orientation` 에 실음. 다른 정책이
쓰는 중력 방향도 같은 쿼터니언에서 나오므로 축 기준이 같음 (두 계산이 1e-15 안에서
같음을 확인함). 오일러로 받는 IMU(xsens)는 자세를 안 주고, 그때 `tracking_node` 는
정책을 켜지 않음.

**관절 이름·부호:** 계약의 `motors.<관절>.huphy_motor` (`right_leg/hip_pitch` 등)를
씀. 로봇 관절각 = MJCF 관절각이고 변환은 도 ↔ rad 뿐임 (다른 정책들과 같음). 기본
자세는 `newwalk` 과 같은 무릎 ±0.35 · 엉덩이 ∓0.175 rad 근처임.

**게인:** 135/6, 75/4, 130/6, 60/2.7 -- `config/robot.yaml` 과 같음. 릴리스는 이 값
그대로 쓰라고 함 (학습 때 게인을 무작위화하지 않았고, 20% 낮으면 넘어지기 시작함).

## 4. 한 판의 흐름

```
off --approach--> approach --(approach_s)--> ready --start_policy--> running
                                                                       hold_start --start_policy--> play --(클립 끝)--> hold_end
```

| 단계 (`stage`) | 정책 안 단계 (`phase`) | 하는 일 |
|---|---|---|
| `off` | - | 아무것도 안 냄 |
| `approach` | - | 지금 자세에서 모션 첫 프레임 자세로 `approach_s` 초 동안 보간 |
| `ready` | - | 그 자세를 고정 목표각으로 냄. 정책 안 씀 |
| `running` | `hold_start` | **정책이** 첫 자세로 서서 균형을 잡음. 이때의 요(yaw)가 클립의 시작 방향이 됨 |
| `running` | `play` | 한 주기에 한 프레임씩 클립을 따라감 |
| `running` | `hold_end` | 클립이 끝남. 첫 자세로 돌아가 균형 (`end_hold:=last_pose` 면 끝 자세). **스스로 꺼지지 않음** |

`start_policy` 를 **두 번** 부름. 첫 번째는 정책을 켜고(`hold_start`), 두 번째는 클립을
재생(`play`). 릴리스 절차가 "체중이 실린 뒤 정책을 켜고 3초 이상 서 있는지 본 뒤
재생" 이라서 둘을 나눔. 패드는 RB+Menu 를 두 번 누름.

멈출 때는 로봇을 잡거나 호이스트로 받친 뒤 `stop_policy` -- 목표각이 끊기면 모션보드가
감쇠 후 토크를 끊음.

## 5. 확인한 것

### 이 레포에서

| 확인 | 결과 |
|---|---|
| 옮긴 파일 13개 sha256 vs 릴리스 `SHA256SUMS.txt` | 모두 같음 (README 는 `RELEASE_README.md` 로 이름만 바꿈) |
| 네트워크 자가 점검 (저장된 입출력 16쌍) | 최대 차이 3.1e-06 (허용 1e-4) |
| 릴리스 기록 `traces/` 재현 (huphy 단위로 넣음, `tests/test_tracking.py`) | A08 5.4e-07 · C02 1.8e-06 · B03 8.9e-07 rad, 563 · 1270 · 693주기 |
| `tracking_node` (ROS) vs 릴리스 러너, 같은 입력 200주기 (`hold_start` 75 + `play` 125) | 행동 0, 목표각 1e-16 rad, 관찰 2e-16 |
| 중력 방향: 우리 `gravity_from_quat` vs 러너 `-R[2, :]` (무작위 쿼터니언 1000개) | 1.1e-15 |
| 추론 시간 (이 작업 PC, 1 스레드) | 중앙값 4.7 ms, 최대 7.7 ms (주기 20 ms) |

로봇 PC 의 추론 시간은 재지 않음 -- 꾸러미 안에서 `python3 example_loop.py --motion C02`
가 `PASS` 와 시간을 냄.

### 릴리스 쪽 (CPU MuJoCo, 로봇 모델 40.057 kg)

자세한 표는 `RELEASE_README.md` 5절. 요약:

- 외란 없음·학습 때 외란·handoff 권장 범위 각 50판: 세 모션 모두 넘어짐 0.
- 클립 끝난 뒤 `last_pose` 로 두면 A08 이 50판 중 8판 넘어짐 -- 그래서 기본이 `first_pose`.
- 버티는 한계: **Kp·Kd × 0.7 에서 A08·C02 가 20판 중 17판 넘어짐**, × 0.8 에서 A08 4판.
  관측 지연 40 ms 에서 A08 8판. 질량 ±5 kg 근처까지, 지연은 한 주기까지 버팀.

우리 시뮬(`sim/`)로는 돌려 보지 않음 -- 몸통 없는 23.63 kg 모델이라 학습 모델과 다르고,
`sim/rollout.py` 는 이 계약을 읽지 않음.

## 6. 실물에서 걸릴 수 있는 것

- **최대 편차 50°.** `robot.yaml` 의 `max_delta_deg: 50.0` 은 목표각이 지금 각도에서
  50° 넘게 떨어지면 50° 로 자름. 이 정책은 목표각을 실제 각도에서 멀리 두어 토크를 내서,
  외란 없는 시뮬에서도 차이가 A08 최대 49.4°(오른쪽 크랭크 B), B03 48.1°(왼쪽 크랭크 B),
  C02 35.7°(왼쪽 엉덩이 롤)임. 잘리면 학습 때와 다르게 움직임.
- **목표각 자름.** 학습 때는 안 잘랐고, 러너가 `target_clip_rad` 로 자름. 정책은 무릎을
  펴는 쪽으로 한계보다 최대 0.44 rad 더 먼 목표를 냄. `policy_status` 의
  `clipped_targets` 가 잘린 주기 수. 더 안쪽으로 자르려면 `clip_margin_deg:=3.0`
  (릴리스가 3° 까지 넘어지지 않음을 확인함).
- **링키지 표 밖.** `policy_status` 의 `outside_linkage_table` 이 0 보다 커지면 크랭크각이
  표 범위를 벗어난 것 -- 노드가 에러 로그를 냄. 로봇을 받치고 멈출 것. 시뮬에서는 한 번도
  없었음.
- **IMU 요 드리프트.** 요는 `hold_start` 를 켤 때 한 번 맞춤. 재생 중 요가 흐르면 목표
  입력이 그만큼 돌아감. 확인 안 됨. C02 가 17.4초로 가장 김.
- **엔코더 영점.** 릴리스는 ±0.015 rad(0.86°)까지 확인함. 실물 영점 오차가 1~2° 면 이
  범위 밖임. 크랭크 영점 오차는 수동 관절 추정에도 들어감.

## 7. 실행

ROS 사용법 전부는 [ros/README.md](../../../ros/README.md) 의 "`supermimic_track3` 의 모션 셋" 과 "`tracking_node`".

```bash
# 2 PC -- 작업 PC. 모션은 셋 중 하나
ros2 launch huphy_ros tracking.launch.py policy:=$HOME/HUPHY/config/policies/supermimic_track3 motion:=C02
ros2 launch huphy_ros tracking.launch.py policy:=$HOME/HUPHY/config/policies/supermimic_track3 motion:=A08
ros2 launch huphy_ros tracking.launch.py policy:=$HOME/HUPHY/config/policies/supermimic_track3 motion:=B03

# 패드 (버튼만). 모션과 상관없이 이 한 줄
ros2 launch huphy_ros gamepad.launch.py policy:=$HOME/HUPHY/config/policies/supermimic_track3
```

| 런치 인자 | 기본 | 무엇 |
|---|---|---|
| `motion` | 없음. **필수** | `A08` · `C02` · `B03` |
| `end_hold` | `first_pose` | 클립 끝난 뒤. `last_pose` 면 끝 자세로 균형 (A08·B03 에는 권하지 않음) |
| `clip_margin_deg` | `0.0` | 목표각을 `target_clip_rad` 보다 이만큼 더 안쪽으로 자름 |
| `approach_s` | `3.0` | 첫 프레임 자세로 가는 시간 |
| `state_stale_ms` | `60.0` | 관절·IMU 가 이보다 낡으면 목표각을 안 냄 |

로봇 없이 꾸러미만 점검 (릴리스 것 그대로):

```bash
cd config/policies/supermimic_track3
python3 tracking_runner.py --self-test      # 네트워크 자가 점검, 모션 셋
python3 example_loop.py --motion C02        # 기록 재현과 추론 시간. PASS 가 나와야 함
```

## 8. 파일

| 파일 | 내용 |
|---|---|
| `policy.onnx` | 네트워크. 입력 `obs_hist` (1, 10, 66), `goal` (1, 630) → `action` (1, 12) |
| `tracking_runner.py` | 릴리스 러너. 관찰·목표를 만들고 ONNX 를 부름. **sha256 이 다르면 안 불러옴** |
| `deploy_contract.json` | 릴리스 계약: 관절 순서, 기본 자세, 게인, 목표각 제한, 관찰·목표 구성, 모션별 시작 자세 |
| `motions/A08.npz` `C02.npz` `B03.npz` | 모션 (50 Hz) |
| `linkage_table.npz` | 크랭크각 2개 → 수동 관절 6개 표. 다리마다 161 × 161 |
| `policy_selftest.npz` | 자가 점검 입출력 16쌍 |
| `traces/*.npz` | 릴리스 시뮬 한 판의 센서 입력과 목표각. 재현 시험이 씀 |
| `example_loop.py` | 릴리스의 가짜 로봇 루프 |
| `requirements.txt` | `numpy`, `onnxruntime` |
| `SHA256SUMS.txt` | 릴리스 sha256 앞 16자리. `control/tracking.py` 가 실행 파일을 여기에 맞춤 |
| `RELEASE_README.md` | 릴리스 설명서 원본 |

sha256 (전체):

```
policy.onnx          2604101bab3709e090d1181bd80fff8f5dd5fc3ee4c23eb675b7de4c12275148
tracking_runner.py   2cb0eaad79762aea14949d9308b331e69eee84346643be5a29f95cec91963dc6
deploy_contract.json bf44bdd887fb438b7bc134f3466a3d13f665960f5544fdbdf81fa1ee3ae6ca75
linkage_table.npz    f0bd6ba528dd8982ffc0003a96a8e9c75f0834b129c657df3e5c70c049c531bd
motions/A08.npz      38921578737719066c2ec0748117f9014ee89bfdeddb16368b28401e55cd8f42
motions/C02.npz      3e641899fc983220d7feb2a0d83b38296ff7e2601d3def5a14c42ac862c5d30a
motions/B03.npz      f73ecae89b7f7854d66cb3a8ef7fe1b6babe120e1e68852f5c05e363a72d9da5
```

## 9. 안 한 것

- 실물 시험.
- 로봇 PC 에 onnxruntime 이 있는지와 거기서의 추론 시간.
- 우리 시뮬에서 돌리기 (`sim/rollout.py` 가 이 계약을 안 읽음).
- `huphy-run` 으로 돌리기 -- ROS `tracking_node` 만 있음.
- 모션 추가. 릴리스는 80개 클립(A01 ~ D20) 중 골라 다시 만들 수 있다고 함
  (`RELEASE_README.md` 9절) -- 다시 만든 꾸러미를 옮기면 정책 파일은 같고 `motions/` 와
  계약만 바뀜.
