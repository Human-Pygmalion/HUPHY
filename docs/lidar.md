# LiDAR — Livox MID-360S 를 ROS 2 로 띄우기

MID-360S 점군·IMU 를 ROS 2 토픽으로 내보내는 법. 드라이버는 Livox 공식
`livox_ros_driver2` 이고 HUPHY 코드와는 아직 묶여 있지 않음 (TF 미정, 아래 5절).

---

## 1. 구성

```
MID-360S (192.168.1.174) ── 스위치 ── 이 PC enp2s0 (192.168.1.50)
                                       Wi-Fi wlp3s0 (192.168.1.30, 인터넷)
```

| 항목 | 값 |
|---|---|
| LiDAR IP | `192.168.1.174` (공장 고정. `192.168.1.1XX`, XX = 시리얼 끝 두 자리) |
| LiDAR MAC | `ec:72:f7:db:57:ad` |
| 호스트 IP | `192.168.1.50` (enp2s0) |
| 포트 | LiDAR 56100–56500, 호스트 56101–56501 (UDP) |
| SDK | Livox-SDK2 → `~/.local` 에 설치 |
| 드라이버 | `~/ros2_ws/src/livox_ros_driver2` |
| 토픽 | `/livox/lidar` PointCloud2 10 Hz (프레임당 ~20,000 점), `/livox/imu` 200 Hz |
| 프레임 | `livox_frame` |

---

## 2. 네트워크 — 이미 되어 있음

유선과 Wi-Fi 가 **같은 192.168.1.0/24 대역**이라 그냥 두면 LiDAR 패킷이 Wi-Fi 로
나감. 그래서 유선 연결에 LiDAR 한 대만 향하는 경로를 박아 둠.

```bash
nmcli con mod "유선 연결 1" \
  ipv4.method manual ipv4.addresses 192.168.1.50/24 \
  ipv4.never-default yes ipv4.route-metric 2000 \
  ipv4.routes "192.168.1.174/32 0.0.0.0 10" \
  ipv6.method disabled
nmcli con up "유선 연결 1"
```

| 설정 | 왜 |
|---|---|
| `never-default`, metric 2000 | 인터넷은 계속 Wi-Fi 로 |
| `192.168.1.174/32` 경로 | LiDAR 만 유선으로 |

확인:

```bash
ip route get 192.168.1.174   # dev enp2s0 src 192.168.1.50 이어야 함
ip route get 8.8.8.8         # dev wlp3s0 이어야 함
ping -c 3 192.168.1.174
```

LiDAR 를 바꾸면 IP 가 바뀜. 경로와 아래 설정 파일의 `ip` 를 같이 고쳐야 함.

---

## 3. 설치 — 새 PC 에서만

이 PC 는 끝나 있음. 다시 할 일은 없음.

```bash
# 의존 패키지
sudo apt install -y ros-humble-pcl-conversions libpcl-dev libapr1-dev

# SDK (시스템 대신 ~/.local 에)
git clone https://github.com/Livox-SDK/Livox-SDK2.git ~/livox/Livox-SDK2
cd ~/livox/Livox-SDK2 && mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/.local
make -j && make install

# 드라이버
cd ~/ros2_ws/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git
cd livox_ros_driver2
cp package_ROS2.xml package.xml
cp -r launch_ROS2 launch
```

`config/MID360s_config.json` 에서 두 값을 고침:

```json
"host_ip": "192.168.1.50",        // host_net_info 안
"ip"     : "192.168.1.174",       // lidar_configs 안
```

빌드 — **이 패키지만**:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select livox_ros_driver2 --cmake-args \
  -DROS_EDITION=ROS2 -DDISTRO_ROS=humble \
  -DCMAKE_LIBRARY_PATH=$HOME/.local/lib -DCMAKE_INCLUDE_PATH=$HOME/.local/include
```

> **드라이버의 `build.sh` 는 쓰지 말 것.** `~/ros2_ws` 의 `build/` `install/`
> `devel/` 을 통째로 지움. 같은 워크스페이스의 `huphy` 패키지까지 날아감.

설정 파일을 고친 뒤에도 다시 빌드해야 반영됨 (`install/` 로 복사돼서 거기서 읽음).

---

## 4. 실행

터미널 하나:

```bash
export LD_LIBRARY_PATH=$HOME/.local/lib:$LD_LIBRARY_PATH   # SDK 가 ~/.local 에 있어서
source ~/ros2_ws/install/setup.bash

ros2 launch livox_ros_driver2 rviz_MID360s_launch.py   # 드라이버 + RViz
# 또는
ros2 launch livox_ros_driver2 msg_MID360s_launch.py    # 드라이버만, 커스텀 메시지
```

| launch | 점군 형식 | 쓰는 곳 |
|---|---|---|
| `rviz_MID360s_launch.py` | `sensor_msgs/PointCloud2` | RViz, 일반 노드 |
| `msg_MID360s_launch.py` | `livox_ros_driver2/CustomMsg` | FAST-LIO 등 Livox 전용 |

RViz 창을 닫아도 드라이버는 계속 돎. 끌 때는 launch 터미널에서 `Ctrl+C`.

`LD_LIBRARY_PATH` 줄은 `~/.bashrc` 에 넣어 두면 매번 안 쳐도 됨.

### 정상이면 보이는 로그

```
successfully change work mode, handle: ...
successfully enable Livox Lidar imu, ip: 192.168.1.174
livox/lidar publish use PointCloud2 format
```

### 확인

```bash
ros2 topic hz /livox/lidar    # ~10 Hz
ros2 topic hz /livox/imu      # ~200 Hz
ros2 topic echo --once --field width /livox/lidar   # ~20000
```

12-17 첫 실행에서 `/livox/lidar` 평균 8.8 Hz, 간혹 0.2 s 간격 (한 프레임 빠짐).
측정 도구 부하일 수 있어 아직 원인 미확인.

---

## 5. TF — 미정

LiDAR 는 **위아래 뒤집혀** 달려 있음. 점군은 `livox_frame` (LiDAR 자체 좌표계) 로
나오므로 그대로 보면 뒤집혀 보임.

정식 반영은 URDF 에 `livox_frame` 링크와 고정 조인트를 넣는 것으로 함. 장착 위치가
담긴 URDF 를 받으면 그때 넣음.

그 전까지 눈으로 볼 때만 임시로:

```bash
# 터미널 하나 더
source /opt/ros/humble/setup.bash
ros2 run tf2_ros static_transform_publisher \
  --roll 3.141592653589793 --frame-id base_link --child-frame-id livox_frame
```

RViz 에서 `Global Options → Fixed Frame` 을 `base_link` 로 바꿈.

- 위치 오프셋 0 으로 둠. 회전만 맞음.
- roll 180° (x 축 기준) 은 앞뒤는 그대로, 위아래만 뒤집힌 장착을 가정한 것.
  앞뒤도 바뀌어 보이면 `--pitch 3.141592653589793` 로 바꿈.
- `huphy_ros` 의 `view.launch.py` 와 같이 띄우면 `base_link` 가 로봇 모델과 이어짐.

드라이버 설정의 `extrinsic_parameter` (roll/pitch/yaw/x/y/z) 로도 돌릴 수 있지만
그러면 점 자체가 변환돼 나와서 TF 와 이중으로 적용될 수 있음. **0 으로 둠.**

---

## 6. 안 될 때

| 증상 | 볼 곳 |
|---|---|
| `error while loading shared libraries: liblivox_lidar_sdk_shared.so` | `LD_LIBRARY_PATH` 에 `~/.local/lib` 빠짐 |
| 로그가 `Init lds lidar success!` 에서 멈춤, 토픽 없음 | `ping 192.168.1.174`, `ip route get 192.168.1.174` 가 enp2s0 인지 |
| ping 은 되는데 점이 안 옴 | 설정 파일 `host_ip` 가 `192.168.1.50` 인지, 고친 뒤 다시 빌드했는지 |
| RViz 에 점이 없음 | Fixed Frame 이 `livox_frame` 이거나, `base_link` 면 위 TF 를 띄웠는지 |
| 빌드에서 PCL 을 못 찾음 | 3절 apt 패키지 |
| 빌드에서 SDK 를 못 찾음 | `--cmake-args` 의 `~/.local` 두 줄 |
