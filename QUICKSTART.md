# 빠른 사용법

레포를 받은 뒤 CAN 을 올리고 정책을 돌리기까지. 왜 그런지는
[루트 README](README.md), ROS 는 [`ros/README.md`](ros/README.md).

```bash
pip install -e .
```

---

## 1. CAN 선

```bash
huphy-can up          # 로봇 돌리기 전에. 내렸다가 1 Mbps 로 올림
huphy-can status      # 어댑터·채널·오류 상태
huphy-can down        # 끝나고
```

채널 이름은 `config/robot.yaml` 에서 읽음. 특정 채널만 하려면 `--channel canr`.

### 안 되면

```bash
huphy-can status
```

| 증상 | 볼 것 |
|---|---|
| 채널이 안 보임 | USB 어댑터가 꽂혀 있는지. `ip -br link show type can` |
| `up` 이 실패 | 권한. `sudo` 가 필요할 수 있음 |
| 올라갔는데 응답이 없음 | 전원, 종단저항, 배선. [`docs/can_communication.md`](docs/can_communication.md) |

---

## 2. 모터가 살아 있나 — 정책 없이

**토크를 넣기 전에 여기부터.**

```bash
huphy-test --robot watch        # 토크 끄고 위치만 읽음. 손으로 움직여 봄
```

`watch` 는 힘이 안 들어감. 손으로 관절을 움직였을 때 값이 따라 변하면 통신·실측이
맞는 것임.

```bash
huphy-test --robot zero                      # 전부 0도로 붙잡음
huphy-test --robot pose knee=20 hip_pitch=-10   # 준 각도로
huphy-test --robot studio                    # 웹에서 토크·게인·자세를 다룸
```

처음 통전할 때는 게인을 낮춰서.

```bash
huphy-test --robot zero --gain-scale 0.3
```

Ctrl-Q 로 멈춤. 끝나면 실패 집계가 찍힘.

---

## 3. 정책

### 있는 정책

| `--policy` | 무엇 | 명령 (`--cmd`) | 단위 | 체크포인트 |
|---|---|---|---|---|
| `walk` | 속도 명령으로 걷기 | `vx` 앞뒤<br>`wz` 돌기 | m/s<br>rad/s | `49999`(기본) `37400` |
| `newwalk` | 속도 명령으로 걷기. **평지만**, 옆걸음 있음 | `vx` 앞뒤<br>`vy` 옆<br>`wz` 돌기 | m/s<br>m/s<br>rad/s | `129400`(기본) |
| `torso_walk` | `newwalk` 과 같은 계약. **상체를 단 로봇**용 | `vx` 앞뒤<br>`vy` 옆<br>`wz` 돌기 | m/s<br>m/s<br>rad/s | `149398`(기본) |
| `fastsac_walk` | 속도 명령으로 걷기. **평지만**, FastSAC 로 학습 | `vx` 앞뒤<br>`vy` 옆<br>`wz` 돌기 | m/s<br>m/s<br>rad/s | `kpkd08to12`(기본) `kpkd09to11` `kpkd07to09` |
| `stair_slope` | 계단·경사 걷기. **앞으로만** | `vx` 앞뒤 | m/s. **0~2** | `99998`(기본) |
| `squat` | 골반 높이를 잡고 서기 | `h_star` 높이 | m. **0.70~0.891** | `5000`(기본) `4500` `4000` |
| `motion545` | 기준 궤적 재생 (13.18초) | **없음** | -- | `30000`(기본) |
| `motion399` | 기준 궤적 재생 (30.22초) | **없음** | -- | `20000`(기본) |
| `supermimic_track3` | 모션 셋 중 하나를 재생. **ROS 만** (`tracking_node`) | **없음** | -- | 체크포인트 없음. 모션 `C02` `A08` `B03` (`motion:=`, 필수) |

전부 50Hz, 관절 12개. 위 셋은 명령을 안 주면 0 — 걷기는 제자리, 스쿼트는 계약의
기본 높이.

아래 셋은 **모션 추종** 정책임. 사람이 줄 명령이 없고 꾸러미에 든 궤적을 재생함.
ROS 에서는 `policy_node` 대신 `motion_node` 를 띄움 (`supermimic_track3` 는 `tracking_node`)
([docs/policies/motion.md](docs/policies/motion.md)).

**`supermimic_track3` 는 `huphy-run` 으로 안 돎** -- 계약 형식이 다르고(관찰 10주기 이력,
앞으로 올 기준 프레임, 쿼터니언, ONNX), ROS `tracking_node` 만 있음. 정책 하나에 모션이
셋(제자리 `C02`, 앞으로 걷기 시작 `A08`, 오른쪽 호 `B03`)이고 `motion:=` 으로 고름.
`onnxruntime` 이 필요함. **실물에서 돌려 본 적 없음** --
[꾸러미 README](config/policies/supermimic_track3/README.md),
[ros/README.md](ros/README.md) 의 "`supermimic_track3` 의 모션 셋".

**`newwalk` 는 관찰이 45칸임** (`walk` 은 44칸). 늘어난 한 칸이 `vy` 이고,
나머지 44칸은 `walk` 과 같은 순서임. 평지에서만 학습했고 **실물에서 돌려 본 적이
없음** (릴리스의 `safety.real_robot_validated: false`). 게인은 지금 `robot.yaml`
값(135/6, 75/4, 130/6, 60/2.7)으로 학습됨.

**`fastsac_walk` 은 칸 배치가 `newwalk` 과 같고 신경망과 기준 자세가 다름.**
FastSAC 로 학습해서 가중치를 `control/fast_sac.py` 가 읽음 (계약의 `format`). 기준
자세가 무릎 0.5 rad·엉덩이 0.32 rad 로 `newwalk` 보다 더 굽힘. 체크포인트 셋은 학습 때
Kp/Kd 를 무작위화한 범위만 다름. **실물에서 돌려 본 적 없고**, 우리 시뮬에서는
`kpkd08to12` 만 섬 -- [꾸러미 README](config/policies/fastsac_walk/README.md).

**`torso_walk` 은 계약이 `newwalk` 과 똑같음.** 관찰 45칸, 명령 셋, 행동 스케일,
기준 자세, 게인, 50Hz 가 전부 같음 -- 참조 입출력 최대차 1.3e-05 로 확인함. 다른
것은 **학습한 로봇**임: `newwalk` 129400 에서 이어 실측 하체로 1만 회, 상체(9.98kg
고정)를 올려 1만 회 더 학습한 149398 임. 모델 총 40.06kg (저울 기준 38.73kg).

**실물에서 돌려 본 적 없음.** 첫 시험 조건이 학습 쪽에서 정해져 있음 (HuphyChan-dev
docs/263) -- 팔 없이, **0.5 m/s 이하**, 한 번에 1~2분, 발목 모터 온도를 기록. 시뮬에서
발목 크랭크 B 평균 토크가 0.5 m/s 에서도 정격을 넘기 때문임. 1.0 m/s 는 한계에 붙음.
영점 오차가 **±0.86° 를 넘으면 학습 범위 밖**이라 영점을 다시 잡고 시험할 것.

**`stair_slope` 는 `wz` 를 못 씀.** `walk` 의 49999 에서 이어
50,000번 더 학습한 것인데, 그 동안 `wz` 를 늘 0 으로만 줬음 (경사 5~30도, 계단
3~18cm 과정). 계약에 `wz` 범위가 `[0, 0]` 으로 적혀 있어서

    --cmd wz=0.2      시작 전에 거부됨
    --teleop 의 A/D   키가 아예 안 생김
    패드 십자키 좌우  십자키가 아예 안 배정됨

이고, 그래도 어딘가에서 0 이 아닌 값이 들어오면 관찰에 넣기 전에 0 으로 잘림.

**명령 이름은 정책이 정함.** `config/policies/<이름>/deploy_contract.json` 에
적혀 있고, 없는 이름을 주면 시작 전에 멈춤.

### 인자

| 인자 | 기본 | 무엇 |
|---|---|---|
| `--policy NAME` | **필수** | `config/policies/<이름>/` 폴더. 경로도 됨 |
| `--cmd NAME=VALUE` | 계약의 기본값 | 명령. 여러 번 줄 수 있음. **실행 내내 고정** |
| `--teleop` | 끔 | 고정 대신 pygame 창으로 실시간 조작 |
| `--checkpoint N` | 계약의 기본 | 같은 정책의 다른 가중치 |
| `--gain-scale S` | 1.0 | 게인 배율. 숫자 둘이면 `나머지 발목` |
| `--approach S` | 3 | 기준 자세까지 옮기는 시간(초) |
| `--duration S` | 없음 | 이 초만 돌고 나옴 |
| `--live [PORT]` | 끔 | 브라우저로 봄. 기본 8770 |
| `--log [DIR]` | 끔 | JSON 으로 남김. 기본 `logs/`, 종류별 폴더 |

---

### 쓰는 법

```bash
huphy-run --policy walk                       # 제자리
huphy-run --policy walk --cmd vx=0.3          # 앞으로
huphy-run --policy walk --cmd vx=0.3 --cmd wz=0.2
huphy-run --policy newwalk --cmd vx=0.3 --cmd vy=0.2    # 평지. 옆걸음도 됨
huphy-run --policy fastsac_walk --cmd vx=0.3            # FastSAC. 기본 kpkd08to12
huphy-run --policy stair_slope --cmd vx=0.5             # 계단·경사. 앞으로만
huphy-run --policy squat --cmd h_star=0.80
huphy-run --policy squat --checkpoint 4500
huphy-run --policy walk --checkpoint 37400   # 예전 기본 (49999 는 37400 에서 이어 학습)
```

3초에 걸쳐 기준 자세로 간 뒤 **Enter 를 눌러야** 정책이 시작됨. **Ctrl-Q** 로 멈춤.

### 실시간 조작

```bash
huphy-run --policy walk --teleop
```

pygame 창이 뜸. 창에서 **Enter 시작**, **Space 속도 0**, **Esc 멈춤**.

| 정책 | 키 |
|---|---|
| `walk` | `W`/`S` 앞뒤, `A`/`D` 돌기. 누르는 동안 가속, 떼면 0 으로 |
| `squat` | `↑`/`↓` 높이 |

상한과 가감속. **상한은 안 주면 그 정책이 학습한 범위**임 (`newwalk` vx 1.5,
`stair_slope` vx 2.0, `walk` 은 계약에 범위가 없어 1.0). 줄일 때 주면 됨.

```bash
huphy-run --policy walk --teleop \
  --max vx=0.5 --accel vx=0.5 --decel vx=1.0
```

화면이 필요함. ssh 면 `ssh -X`.

### 첫 통전

```bash
huphy-run --policy walk --gain-scale 0.3 --duration 10
```

`--gain-scale` 은 게인을 낮춰 첫 통전을 확인하는 용도임. **정책은 학습 게인을
전제로 하므로 낮추면 시뮬과 다르게 움직임.**

---

## 4. 보면서 돌리기

```bash
huphy-run --policy walk --live
```

`http://<이 기계 IP>:8770` 에서 관절 목표·실측을 봄. 같은 망의 다른 기계에서도
열림. 포트를 바꾸려면 `--live 9000`.

```bash
huphy-run --policy walk --log
```

`logs/policy/` 와 `logs/latency/` 에 JSON 으로 남김. 열어 보는 법.

```
tools/policy_viewer.html      정책 입출력
tools/latency_viewer.html     관절별 응답 지연
```

둘 다 쓸 수 있음.

```bash
huphy-run --policy walk --live --log
```

---

## 5. 통신이 이상할 때

```bash
huphy-run --policy walk --drain-ms 6   # 정책은 50Hz(20ms) 라 4 보다 늘릴 여유가 있음
```

| 인자 | 무엇 |
|---|---|
| `--drain-ms 6` | 응답을 기다리는 시간을 늘림. 기본 4ms (100Hz 에서는 4 가 사실상 상한, 50Hz 면 더 늘려도 됨) |
| `--send-mode seq` | 한 모터씩 보냄. 기본은 `burst`(6개를 연달아). burst 는 모터마다 호스트 id 가 0xF0+id 여야 하고, 아니면 연결할 때 멈춤 -- 그때 쓰는 길 |
| `--extra` | 추가 값(모터 전류 iq·전압 VBUS)을 중간중간 읽어 옴. 실시간 뷰어와 `--log` 기록에 `extra/<모터>/iq·temp·vbus` 열이 생김. burst 에서만. 한 주기 읽기 수는 `--extra-per-cycle N` (다리당, 기본 2) |
| `--hz 100` | 모터 전송 주기. 정책은 항상 자기 주기(50Hz)로만 불리고, 그 사이는 직전 목표를 반복 전송 |
| `--profile` | `huphy-run` 만. 끝에 한 주기 안 단계(관측/정책/송신/수거)별 소요 시간을 평균·p95·최대로 찍음. 주기를 못 지킬 때 어느 단계가 범인인지 좁힘 |

끝나면 실패 집계가 찍힘. 자세한 것은
[`docs/can_communication.md`](docs/can_communication.md).

---

## 자주 쓰는 것만

```bash
huphy-can up                                          # 선 올리기
huphy-test --robot watch                              # 손으로 움직여 확인
huphy-test --robot zero --gain-scale 0.3              # 토크 넣어 보기
huphy-run --policy walk --gain-scale 0.3 --duration 10
huphy-run --policy walk --teleop --live
huphy-can down                                        # 끝나고
```

멈춤은 **Ctrl-Q**. 멈출 때 `kp=0` 으로 속도를 죽인 뒤 토크를 끊음 (5초).

로봇에 올리기 전에 같은 꾸러미를 시뮬에서 돌려 볼 수 있음 -- `python3 sim/rollout.py
--policy walk` (`pip install mujoco` 필요, [sim/README.md](sim/README.md)). 시작도
명령도 실물과 같음 -- 기준 자세로 기다리다 Enter 로 시작하고, `--cmd` 나 `--teleop`
으로 명령을 넣음.

---

## 그 밖의 명령

| | |
|---|---|
| `huphy-commission` | 조립할 때 한 번. 영점·가동범위 실측 |
| `huphy-bringup` | 관절 하나씩 골라 움직여 보는 메뉴 |
| `huphy-imu` | IMU 설정·부착 방향 확인 |
| `huphy-current` | 전류계로 로봇 전체 DC 전류를 봄. 꽂았을 때만 |
| `python3 sim/rollout.py --policy walk` | 실물 대신 MuJoCo 에서 돌려 봄 ([sim/README.md](sim/README.md)) |

`--help` 로 각자 인자를 볼 수 있음.
