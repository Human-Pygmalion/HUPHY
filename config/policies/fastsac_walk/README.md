# fastsac_walk — FastSAC 평지 속도 걷기

T1206 하반신이 **평지에서 속도 명령 (vx, vy, wz) 을 따라 걷는** 정책임. 학습 알고리즘이
FastSAC 이라, 이 저장소의 다른 정책들(rsl_rl PPO)과 신경망 모양이 다름. 그래서 계약의
체크포인트마다 `"format": "fast_sac"` 이 적혀 있고, 가중치는
[`control/fast_sac.py`](../../../src/huphy/control/fast_sac.py) 가 읽음.

**실물에서 돌려 본 적 없음.** 학습 쪽도 실물 주행은 검증하지 않았다고 적고 있음.

## 1. 출처

```
Human-Pygmalion/HuphyChan-dev  브랜치 generalized-union-dr
  커밋 79fbf9a7a766e97e560c2ad6b13b50938984bba5 (2026-12-22)
  deploy_asset/pyg_t1206_fastsac_dr1219_100000/
```

| 이 폴더 | 원본 |
|---|---|
| `deploy_contract.json` | 원본 `deploy_contract.json` 의 값을 이 저장소 계약 형식으로 옮겨 적음 |
| `kpkd08to12_100000.pt` | `models/kpkd08to12/model_0100000.pt` (바이트 그대로) |
| `kpkd09to11_100000.pt` | `models/kpkd09to11/model_0100000.pt` |
| `kpkd07to09_100000.pt` | `models/kpkd07to09/model_0100000.pt` |
| 계약의 `golden` | `models/<이름>/reference_io.npz` 의 32쌍 그대로 |

원본의 `policy.onnx` 는 가져오지 않았음 -- 이 저장소는 `.pt` 를 numpy 로 읽음. 해시만
계약의 `onnx_sha256` 에 남김.

**처음에는 50,000 step 꾸러미(`pyg_t1206_fastsac_dr1219_50000`, 커밋 15f247a7)를 넣었고,
2026-12-23 에 100,000 step 으로 바꿈.** 원본 계약은 두 꾸러미가 한 글자도 다르지 않아서
바뀐 것은 가중치·참조 입출력·해시·출처뿐임. 50,000 step 가중치는 이 폴더에서 뺐음
(git 기록에는 남음).

## 2. 체크포인트 셋

같은 설정으로 따로 학습한 정책 셋임. 다른 것은 **학습할 때 시뮬레이터의 Kp/Kd 를
명목값의 몇 배로 무작위화했는지** 하나뿐이고, 입출력·기본 자세·자르기 범위는 셋이 같음.

| `--checkpoint` | 학습 때 Kp/Kd 배율 | 학습 task | W&B 런 |
|---|---|---|---|
| `kpkd08to12` (**기본**) | 0.8–1.2 | `Pygmalion-T1206-Velocity-Flat-KneeBent-DR1219-KpKd08to12` | `y2nb2uqu` |
| `kpkd09to11` | 0.9–1.1 | `...-KpKd09to11` | `xswexr2j` |
| `kpkd07to09` | 0.7–0.9 | `...-KpKd07to09` | `fjnqyd90` |

셋 다 100,000 step 체크포인트임 (`global_step` 100000). 각각 같은 조건의 50,000 step
체크포인트에서 50,000 step 을 더 학습한 것이고, 경사 커리큘럼을 시작하기 전의 평지
정책임 (원본 README). 기본을 `kpkd08to12` 로 둔 이유는 5절의 시뮬에서 셋 중 이것만 섰기
때문임. 학습 쪽은 어느 것을 권하지 않았음.

학습 조건 (원본 README 와 체크포인트의 `args` 기준):

- T1206 하반신, 몸통 고정 모델. 평지. 시작 자세는 무릎을 굽힌 `INIT_STATE_KNEEBENT`
- 환경 4,096개 (원본 README. 체크포인트에는 이 값이 없음)
- 학습 환경 설정 `pygmalion_flat_union_dr_from_scratch_env_cfg` (원본 `verify_mjlab.py`)
- actor: 45 -> 512 -> 256 -> 128 -> 12. 층마다 LayerNorm 뒤 SiLU, 출력에 tanh
- `use_symmetry` 켬, `gamma` 0.97, batch 8192, bf16 혼합 정밀도 (가중치는 float32 로 저장됨)

## 3. 입출력

50 Hz. 관찰 45칸·행동 12칸이고 **칸 배치가 `newwalk` 과 같음.**

| 칸 | 무엇 | 단위 |
|---|---|---|
| 0–2 | 자이로 | rad/s |
| 3–5 | 중력 방향. 똑바로 서면 (0, 0, −1) | 단위벡터 |
| 6–17 | 직전 주기 모터각 − 기본 자세 | rad |
| 18–29 | 지금 모터각 − 기본 자세 | rad |
| 30–41 | 직전 행동 (자르기 전, 신경망 출력 그대로) | — |
| 42–44 | 명령 vx, vy, wz | m/s, m/s, rad/s |

관절 순서는 R hip_pitch, hip_roll, hip_yaw, knee, crank_A, crank_B, 그 다음 L 같은 순서.
발목은 발목각이 아니라 크랭크 A/B 모터각임.

명령 학습 범위: vx ±1.5 m/s, vy ±1.0 m/s, wz ±1.0 rad/s. 밖의 값은 관찰에 넣기 전에 잘림.

목표각 = 기본 자세 + 0.25 × 행동, 그 뒤 관절별 범위로 자름 (`newwalk` 과 같은 범위).

### 신경망이 rsl_rl 정책과 다른 점

```
x = (관찰 - mean) / (std + 0.01)           rsl_rl 과 같음
x = SiLU(LayerNorm(W x + b))   x 3         rsl_rl 은 ELU, LayerNorm 없음
행동 = tanh(W x + b) * action_scale        rsl_rl 은 tanh 없음 (출력에 상한 없음)
```

`action_scale` 은 관절마다 `max(|자르기 끝 − 기본 자세|) / 0.25` 임 (hip_pitch 6.59,
hip_roll 5.55, hip_yaw 2.83, knee 5.96, crank_A 4.91, crank_B 4.92). 그래서 목표각은
기본 자세에서 먼 쪽 범위 끝까지만 가고, 가까운 쪽으로 넘는 것은 자르기가 막음.

## 4. 기본 자세 — `newwalk` 보다 무릎을 더 굽힘

| 관절 (R / L) | 이 꾸러미 | `newwalk` |
|---|---|---|
| hip_pitch | −0.32 / +0.32 rad (∓18.3°) | ∓0.175 rad (∓10.0°) |
| knee | +0.5 / −0.5 rad (±28.6°) | ±0.35 rad (±20.1°) |
| crank_A | +0.1480 / −0.1480 rad | ±0.1440 rad |
| crank_B | −0.1511 / +0.1511 rad | ∓0.1471 rad |
| hip_roll, hip_yaw | 0 | 0 |

`huphy-run` 과 ROS `policy_node` 는 정책을 켜기 전에 이 자세로 옮김 (`--approach`,
`/huphy/approach`). 다른 꾸러미의 기본 자세로 붙잡아 둔 채 이 정책을 켜면 첫 주기에
무릎이 8.5° 한 번에 튐.

게인: 학습 시뮬레이터의 명목값이 hip_pitch·hip_roll 135/6, hip_yaw 75/4, knee 130/6,
crank 60/2.7 이고 `config/robot.yaml` 값과 같음. 계약의 `nominal_kp`·`nominal_kd`·
`effort_limit_nm` 은 기록용이고 실행기가 읽지 않음.

## 5. 확인한 것

### 학습 쪽 (`verification.json`)

mjlab 에서 관찰 노이즈·지연·무작위 이벤트·종료 조건을 끄고, 명령 5종(정지, vx 0.6,
vy 0.3, wz 0.5, vx −0.4·wz −0.3) × 100틱 = 500틱 동안 원본 PyTorch·ONNX·배포 러너의
관찰·행동·목표각을 비교함. 최대 차이 1.5e-05. **입출력이 같다는 것까지이고, 넘어지는지·
명령을 얼마나 따르는지는 재지 않았음.**

목표각이 자르기 범위 끝에 닿은 횟수 (500틱 × 12관절 = 6,000개 중): kpkd08to12 501
(8.4 %), kpkd07to09 1,379 (23.0 %), kpkd09to11 371 (6.2 %).

### 이 저장소 (2026-12-23, 100,000 step)

| 대조 | 결과 |
|---|---|
| 참조 입출력 32쌍 (원본 PyTorch actor 출력) vs `fast_sac.load` | 최대 4.6e-06 (08to12) · 4.5e-06 (09to11) · 6.3e-06 (07to09). 허용치 1e-4 |
| 원본 `policy.onnx` (onnxruntime 1.23.2) vs `fast_sac.load`, 입력 2,032개 | 최대 1.5e-05 |
| 우리 `deploy.Runner` vs 원본 `policy_runner.VelocityPolicy`, 무작위 센서값 200틱 | 관찰 최대 1.3e-05, 목표각 최대 3.2e-06 rad |

세 번째 줄이 관찰 조립(순서·기본 자세 빼기·이력·직전 행동)과 목표각(오프셋·배율·
자르기)까지 원본 배포 러너와 같다는 것임.

### 우리 시뮬 (`sim/rollout.py`, 8초씩, 초기조건 흔들기 없음)

| 체크포인트 | 정지 | vx 0.3 | vy 0.3 | wz 0.5 |
|---|---|---|---|---|
| `kpkd08to12` | 섬, 기울기 최대 0.23 | 섬, 0.27 | 섬, 0.24 | 섬, 0.23 |
| `kpkd09to11` | **1.70초에 넘어짐** | **3.36초에 넘어짐** | **5.38초에 넘어짐** | **1.28초에 넘어짐** |
| `kpkd07to09` | **2.14초에 넘어짐** | **2.44초에 넘어짐** | **2.72초에 넘어짐** | **2.10초에 넘어짐** |

50,000 step 때도 `kpkd08to12` 만 섰음 (정지 0.30, vx 0.3 에서 0.56). 100,000 step 은
같은 조건에서 기울기가 더 작음.

`newwalk` 은 같은 시뮬에서 정지 기울기 최대 0.02 로 섬 (`sim/README.md`).

**이 결과로 정책이 나쁘다고 결론 내릴 수 없음.** 우리 시뮬 모델
(`sim/assets/pygmalion_legonly_ab.xml`)은 몸통이 없는 23.63 kg 이고, 학습은 몸통을 고정한
T1206 모델로 했음. 학습 레포의 `supermimic_tracking/data/pyg_t1206/pyg_t1206_sim.xml` 은
40.057 kg 인데, 이 정책을 학습한 MJCF 가 그 파일인지는 확인하지 못했음 (원본
`verify_mjlab.py` 는 MJCF 경로를 인자로 받음).

**시뮬은 `--no-ghost` 로 돌릴 것.** 크랭크 목표가 ±1 rad 가까이 가면 (자르기 ±1.08)
`sim/huphy_sim/build.py` 의 명령 자세 그리기가 링키지 풀이에 실패해
(`LoopUnsolvedError`) 롤아웃이 죽음 -- `--view` 를 안 줘도 그럼. 50,000 step
`kpkd08to12` 의 vx 0.3 에서 실제로 죽었고, 100,000 step 은 위 vx 0.3 세 조건에서는 안
죽었지만 정책 출력에 달린 것이라 끄고 돌림.

## 6. 실행

```bash
huphy-run --policy fastsac_walk --cmd vx=0.3                     # 기본 kpkd08to12
huphy-run --policy fastsac_walk --checkpoint kpkd09to11 --cmd vx=0.3
python3 sim/rollout.py --policy fastsac_walk --cmd vx=0.3 --duration 8 --no-ghost
ros2 launch huphy_ros policy.launch.py policy:=config/policies/fastsac_walk checkpoint:=kpkd09to11
```

ROS 명령 토픽은 `newwalk` 과 같음 (`/huphy/cmd_vel` 의 `linear.x`·`linear.y`·`angular.z`).

켤 때 `load_model` 이 sha256 과 참조 입출력 32쌍을 확인하고, 어긋나면 모터를 켜기 전에
멈춤.

## 7. 안 된 것

- 실물 주행. 학습 쪽·이 저장소 둘 다 안 함
- 걷기 성능 측정 (넘어짐 비율, 명령 추종). 학습 쪽 검증은 입출력 대조뿐임
- 학습 모델과 같은 질량의 모델로 우리 코드 경로를 돌리는 것 (5절)
