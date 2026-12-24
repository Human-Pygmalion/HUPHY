"""패드 조작 노드 — 작업 기계에서 돎. Xbox 패드로 명령·시작·멈춤.

    ros2 launch huphy_ros gamepad.launch.py policy:=$HOME/HUPHY/config/policies/walk

`teleop_node` 와 내는 것이 같음 (`/huphy/cmd_vel`, `/huphy/h_star`, 서비스 넷).
다른 것은 입력뿐임 -- pygame 창 대신 `joy` 패키지의 `joy_node` 가 내는
`sensor_msgs/Joy` 를 `/joy` 에서 받음. `gamepad.launch.py` 가 둘을 같이 띄움.


## 조작할 명령이 없는 정책

모션 추종 정책(`motion545` · `motion399`)은 사람이 줄 명령이 없음 -- 따라갈 궤적이 꾸러미
안에 있음. 그때는 **스틱만 할 일이 없고 버튼 다섯 개는 그대로임.**

    ros2 launch huphy_ros gamepad.launch.py policy:=$HOME/HUPHY/config/policies/motion545

`cmd_vel` 은 그 경우에도 **0 만 20Hz 로 계속 냄.** 값이 쓰이지 않지만 그것이 이
노드가 살아 있다는 신호임 -- 끊기면 `control_node` 가 감쇠 후 토크를 끊고
(`stop_on_input_loss`) `motion_node` 가 재생을 멈춤 (`stop_on_cmd_loss`). 안 내면
패드가 죽어도 로봇이 계속 돌고 B 를 누를 수단이 없어짐.


## 조작 (버튼 번호는 연결 방식마다 다름 -- 아래 "배치")

    왼쪽 스틱 세로     vx        위로 밀면 +
    오른쪽 스틱 가로   vy        왼쪽으로 밀면 +   (vy 가 있는 정책만)
    십자키 가로        wz        왼쪽을 누르면 +
    십자키 세로        h_star    (h_star 가 있는 정책만)

    RB  누르고 있는 동안만 속도가 나감 (데드맨). 떼면 0
    A        /huphy/approach        기준 자세로 -- 토크가 켜져 있을 때만 보냄
    RB+Menu  /huphy/start_policy    정책 시작 -- RB 를 누르고 있는 동안에만
    B        /huphy/stop_policy -> /huphy/disable. 노드는 계속 돎 -- 다시 View 1초부터
    View 1초 /huphy/enable          토크 넣기


## 위험한 둘에는 조건을 걸어 둠

**토크 넣기(View)는 `enable_hold_s`(기본 1.0초) 동안 계속 눌려 있어야** 한 번 나감.
토크가 들어가는 순간이 가장 위험해서, 패드를 집다가 한 번 눌리는 것으로는 안 나가게
한 것임. 뗐다 다시 눌러야 또 나감.

**정책 시작(Menu)은 RB 를 누르고 있는 동안에만** 나감. RB 는 속도를 내보내는 데드맨
이기도 해서, 이 조건은 "손이 데드맨에 가 있어야 정책이 돈다" 가 됨. RB 없이 Menu 를
누르면 안 보내고 이유만 로그로 남김. 그 뒤 **Menu 를 누른 채로 RB 를 더해도 안 나감**
-- 서비스는 버튼이 안 눌림에서 눌림으로 바뀐 주기에만 부르기 때문임. Menu 를 뗐다가
RB 를 먼저 쥐고 다시 눌러야 함. RB 를 떼면 정책은 계속 돌지만 속도 명령이 0 이
되어 제자리걸음이 됨 -- 멈추는 것은 B 임.


## 배치 -- USB 와 블루투스의 번호가 다름

같은 패드라도 `joy_node` 가 내는 번호가 연결 방식마다 다름. **버튼 수로 가림** (`LAYOUTS`):

    배치        버튼 수  View  Menu  RB  A  B  오른쪽 스틱 가로  십자키 가로
    usb         11       6     7     5   0  1  축 3              축 6   (커널 xpad 기준)
    bluetooth   16       10    11    7   0  1  축 2              축 6   (2026-10-29 Xbox Wireless 실측)

**둘 다 아니면 버튼·스틱을 전부 무시하고 속도 0 만 냄** -- 번호를 모르는 채로 쓰면 엉뚱한
버튼이 토크를 넣음 (블루투스로 붙였는데 usb 번호를 쓰면 LB 가 "View" 가 됐었음).
`layout:=usb|bluetooth` 로 고정하거나, `button_<이름>`/`axis_<이름>` 으로 칸 하나씩 덮음.

`game_controller_node` (SDL 표준 배치)는 안 씀 -- Ubuntu 22.04 의 SDL 2.0.20 이 블루투스
Series X 패드를 잘못 알아서 RB 가 안 잡히고 View 가 8번으로 나왔음.


## 스틱 값 -> 명령 값

    명령 값 = 스틱값 × 그 명령의 max

`max` 는 `teleop.make_axes` 가 정책 계약에서 뽑은 값임 (`--max` 로 덮을 수 있음).
`teleop_node` 는 키가 켜짐/꺼짐뿐이라 `accel`/`decel` 로 값을 올리고 내리지만, 스틱은
-1.0~+1.0 이 바로 오므로 그 램프를 안 씀.

**십자키에 배정된 속도 명령(`wz`)만 그 램프를 씀** (`LAYOUTS` 의 `digital`). 십자키는
스틱과 달리 0 아니면 ±1 뿐이라, 그대로 곱하면 한 번 누르는 것이 곧바로 `max` 가 됨
-- 키보드(`teleop_node`)와 같게 누르는 동안 `accel` 로 올리고 떼면 `decel` 로 0 까지
내림.

`h_star` 는 범위 안에서 움직여야 하므로 십자키를 누른 동안 `accel`(기본 0.05 m/s)
만큼 더하고 계약의 범위로 자름.

스틱을 놓아도 0 이 정확히 안 나옴. `deadzone`(기본 0.08) 미만은 0 으로 봄.


## 끊겼을 때

**패드가 끊기거나 이 노드가 죽으면 감쇠 후 토크가 꺼짐.**

    패드가 끊김     /joy 가 `joy_timeout_s`(기본 0.5초) 넘게 안 옴 (선이 빠짐, 블루투스 끊김,
                    joy_node 가 죽음) -> 이 노드가 명령(`cmd_vel`/`h_star`)을 **안 냄**
    이 노드가 죽음  명령이 끊김 (Ctrl-C 포함 -- 속도 0 을 한 번 내고 끝남)

둘 다 명령 토픽이 0.5초 넘게 끊긴 것으로 나타나고, `control_node` 가 CONTROL 을 멈춰 감쇠
5초 뒤 토크를 끊음 (`stop_on_input_loss`). `policy_node` 도 정책을 끔 (`stop_on_cmd_loss`).
속도만 0 으로 두고 토크를 남기면 B 를 누를 패드가 없어 멈출 수단이 없음 (2026-11-02).
패드가 다시 붙으면 다시 내므로 View 1초부터 다시 시작함.

이 노드는 이상한 입력·거절 응답·콜백 예외로 죽지 않음 (`_swallow`) -- 죽으면 B 도 같이
죽기 때문임. 범위 밖 버튼 번호는 안 눌린 것, NaN·범위 밖 스틱 값은 0 또는 ±1 로 봄.

B 는 정책과 토크만 끄고 이 노드는 그대로 둠 -- 창이 없어 다시 띄우기 번거롭기 때문임
(`teleop_node` 의 Esc 는 창을 닫으며 노드도 끝냄). 멈추는 몇 초 동안에도 속도 0 을 계속
내서 끊김으로 잘못 보이지 않게 함.
"""

from __future__ import annotations

import math
import time
from pathlib import Path
from typing import Dict, List, Optional

import rclpy
from rclpy.executors import ExternalShutdownException
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Joy
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from huphy.control import deploy, teleop, tracking

from . import logbridge
from .teleop_node import _name_values

PUBLISH_HZ = 20.0
STATUS_STALE_S = 1.0
"""상태 토픽이 이만큼 안 오면 그 노드가 없는 것으로 봄. 둘 다 5Hz 로 냄."""

AXES = ("vx", "vy", "wz", "h_star")
"""스틱·십자키로 움직이는 명령."""

BUTTONS = ("deadman", "approach", "start_policy", "stop", "enable")
"""버튼으로 하는 일. RB 데드맨, A 기준 자세, Menu 정책 시작, B 끔, View 토크."""

LAYOUTS = {
    "usb": {
        # 커널 xpad + joy_node(SDL joystick). 0 LX 1 LY 2 LT 3 RX 4 RY 5 RT 6 십자가로 7 십자세로
        "buttons_n": 11,
        "axes": {"vx": 1, "vy": 3, "wz": 6, "h_star": 7},
        "digital": (6, 7),
        # 0 A 1 B 2 X 3 Y 4 LB 5 RB 6 View 7 Menu 8 Xbox 9 LS 10 RS
        "buttons": {"deadman": 5, "approach": 0, "start_policy": 7, "stop": 1, "enable": 6},
    },
    "bluetooth": {
        # 2026-10-29 Xbox Wireless Controller 를 블루투스로 붙여 실측 (/joy 기록과
        # tools/gamepad_viewer.py 로 확인 -- 0~14 는 커널 번호와 같고 joy_node 가 15 를 더 붙임).
        # 축 (joy_node 는 위·왼쪽을 + 로 뒤집어 냄):
        #   0 왼쪽 가로  1 왼쪽 세로  2 오른쪽 가로  3 오른쪽 세로  4 RT  5 LT  6 십자 가로  7 십자 세로
        "buttons_n": 16,
        "axes": {"vx": 1, "vy": 2, "wz": 6, "h_star": 7},
        "digital": (6, 7),
        # 버튼: 0 A(아래)  1 B(오른쪽)  2 C(빈 칸)  3 X(왼쪽)  4 Y(위)  5 Z(빈 칸)  6 LB  7 RB
        #       8 LT 버튼  9 RT 버튼  10 View  11 Menu  12 Xbox  13 왼쪽 스틱 누름  14 오른쪽 스틱 누름
        #   C·Z 는 옛 게임패드 형식의 빈 자리라 USB 배치보다 X 부터 한 칸씩 밀림.
        "buttons": {"deadman": 7, "approach": 0, "start_policy": 11, "stop": 1, "enable": 10},
    },
}
"""연결 방식별 번호. `joy_node` 가 내는 버튼 수로 고름 (`_pick_layout`)."""


def _ramp(now: float, want: float, axis, dt: float) -> float:
    """`now` 를 `want` 쪽으로 한 주기만큼 옮김. 0 으로 돌아가거나 방향을 바꾸는 쪽은
    `decel`, 속도를 올리는 쪽은 `accel` 을 씀 (`teleop` 의 키 조작과 같은 규칙).
    """
    if now == want:
        return want
    rate = axis.accel if abs(want) > abs(now) and now * want >= 0 else axis.decel
    step = rate * dt
    if want > now:
        return min(now + step, want)
    return max(now - step, want)


class GamepadNode(Node):
    def __init__(self) -> None:
        super().__init__("huphy_gamepad")
        self.log_handler = logbridge.forward(self.get_logger())

        self.declare_parameter("policy", "")
        for k in ("max", "accel"):
            self.declare_parameter(k, "")
        self.declare_parameter("deadzone", 0.08)
        self.declare_parameter("enable_hold_s", 1.0)
        self.declare_parameter("joy_timeout_s", 0.5)
        self.declare_parameter("layout", "auto")
        for name in AXES:
            self.declare_parameter(f"axis_{name}", -1)      # -1 = 배치 표를 따름
        for name in BUTTONS:
            self.declare_parameter(f"button_{name}", -1)

        folder = self.get_parameter("policy").value
        if not folder:
            raise SystemExit("policy 파라미터에 정책 꾸러미 폴더를 줄 것 (policy_node 와 같은 것)")
        try:
            # SuperMimic 꾸러미(supermimic_track3)는 계약이 달라 deploy.load 로 못 읽음.
            # 명령 칸이 없는 정책이라 이름만 있으면 됨 -- 버튼만 쓰는 패드가 됨.
            if tracking.is_package(Path(folder)):
                self.policy = tracking.Commandless(Path(folder))
            else:
                self.policy = deploy.load(Path(folder))
        except (deploy.ContractError, ValueError, OSError) as e:
            raise SystemExit(f"{e}") from e
        self.buttons_only = not self.policy.commands
        """조작할 명령이 없는 정책인가. **모션 추종 정책이 그럼** (`motion545` · `motion399`)
        -- 따라갈 궤적이 꾸러미 안에 있어서 사람이 줄 값이 없음.

        스틱은 할 일이 없고 버튼 다섯 개(View·A·RB+Menu·B)는 그대로임. `cmd_vel` 은
        **값 없이 0 만** 계속 냄 -- 그것이 이 노드가 살아 있다는 신호이고, 끊기면
        `control_node` 가 감쇠로 들어가고 `motion_node` 가 재생을 멈춤
        (`stop_on_input_loss` / `stop_on_cmd_loss`). 신호를 안 내면 패드가 죽어도
        로봇이 계속 돎 -- B 를 누를 수단이 없어짐.
        """

        overrides = {k: _name_values(str(self.get_parameter(k).value), k)
                     for k in ("max", "accel")}
        try:
            axes = teleop.make_axes(self.policy.commands.values(), overrides)
        except teleop.TeleopError as e:
            raise SystemExit(f"gamepad: {e}") from e
        self.axes = {a.name: a for a in axes}

        unmapped = sorted(set(self.axes) - set(AXES))
        if unmapped:
            raise SystemExit(
                f"{self.policy.name}: 패드에 배정할 자리가 없는 명령 {unmapped}. "
                f"배정된 것: {list(AXES)}")
        self.layout_name = str(self.get_parameter("layout").value)
        if self.layout_name not in ("auto", *LAYOUTS):
            raise SystemExit(f"layout 은 auto / {' / '.join(LAYOUTS)} 중 하나 (받은 값 {self.layout_name!r})")
        self.axis_override = {n: int(self.get_parameter(f"axis_{n}").value) for n in AXES}
        self.button_override = {k: int(self.get_parameter(f"button_{k}").value) for k in BUTTONS}
        self.layout: Optional[str] = None
        """지금 쓰는 배치. 첫 `/joy` 를 보고 정함. None 이면 번호를 몰라서 패드를 무시함."""
        self.axis_index: Dict[str, int] = {}
        self.digital_axes: set = set()
        """0 아니면 ±1 로만 오는 축 번호 (십자키). 이 축의 속도 명령은 램프를 씀."""
        self.button_index: Dict[str, int] = {}
        self._buttons_n: Optional[int] = None
        self.deadzone = float(self.get_parameter("deadzone").value)
        self.enable_hold_s = float(self.get_parameter("enable_hold_s").value)
        self.joy_timeout_s = float(self.get_parameter("joy_timeout_s").value)

        self.velocity_names = [a.name for a in axes if a.kind == "velocity"]
        self.height_names = [a.name for a in axes if a.kind == "height"]
        self._swallowed: set = set()
        """이미 알린 예외 (`_swallow`). 같은 것을 매 주기 찍지 않으려고."""
        self.values: Dict[str, float] = {a.name: a.start for a in axes}
        """지금 내보내는 명령 값. 속도는 매 주기 스틱에서 다시 정하고, 높이는 쌓임."""

        self.cmd_vel_pub = (self.create_publisher(Twist, "/huphy/cmd_vel", 10)
                            if self.velocity_names or self.buttons_only else None)
        """속도 명령이 있는 정책이면 스틱 값을, `buttons_only` 면 0 만 냄.

        둘 다 아닌 경우(높이만 쓰는 `squat`)는 `h_star` 가 그 자리를 함."""
        self.h_star_pub = (self.create_publisher(Float64, "/huphy/h_star", 10)
                           if "h_star" in self.height_names else None)

        self.joy: Optional[Joy] = None
        self.joy_at = 0.0
        self.pressed: Dict[str, bool] = {k: False for k in BUTTONS}
        """직전 주기에 눌려 있었나. 안 눌림 -> 눌림 으로 바뀐 주기에만 서비스를 부름."""
        self.enable_since: Optional[float] = None
        """View 를 누르기 시작한 시각. 떼면 None."""
        self.enable_sent = False
        """이번에 누르고 있는 동안 이미 보냈나. 떼면 False 로 돌아감."""
        self.warned_joy = False

        self.mode: Optional[str] = None
        self.mode_at = 0.0
        self.stage: Optional[str] = None
        self.stage_at = 0.0
        self.create_subscription(Joy, "/joy", self._on_joy, 10)
        self.create_subscription(DiagnosticArray, "/huphy/loop_status", self._on_loop, 10)
        self.create_subscription(DiagnosticArray, "/huphy/policy_status", self._on_policy, 10)

        self._triggers = {
            name: self.create_client(Trigger, f"/huphy/{name}")
            for name in ("enable", "approach", "start_policy", "stop_policy", "disable")
        }
        self.stop_reason: Optional[str] = None
        """B 를 받으면 채움. 끄는 절차는 메인 루프가 함 -- 콜백 안에서 서비스 응답을
        기다리면 같은 실행기가 막힘. 끝나면 비우고 다시 패드를 받음."""
        self.last_tick = time.monotonic()

        self.create_timer(1.0 / PUBLISH_HZ, self._tick)
        self.get_logger().info(
            f"{self.policy.name}  패드: "
            + ("스틱 없음 (조작할 명령이 없는 정책 -- cmd_vel 로 0 만 내서 살아 있음을 알림)  "
               if self.buttons_only else
               f"스틱 {sorted(self.axes)}  RB 누른 동안만 속도  ")
            + f"A 기준 자세  RB+Menu {'모션' if self.buttons_only else '정책'} 시작  B 끔  "
            + f"View {self.enable_hold_s:g}초 토크 넣기  -- 배치 {self.layout_name} "
            + f"(첫 /joy 를 보고 정함)")

    # ---- 들어오는 것 -------------------------------------------------------
    def _on_joy(self, msg: Joy) -> None:
        try:
            if len(msg.buttons) != self._buttons_n:
                self._pick_layout(len(msg.buttons))
            self.joy, self.joy_at = msg, time.monotonic()
        except Exception as e:  # noqa: BLE001 - 이상한 /joy 하나로 노드가 죽으면 안 됨
            self._swallow("/joy 처리", e)

    def _pick_layout(self, buttons_n: int) -> None:
        """버튼 수로 배치를 고름. 모르는 수면 `layout` 을 None 으로 -- 패드를 무시함.

        도중에 바뀌면(블루투스를 끊고 USB 로 꽂음) 다시 고르고, 누른 상태를 전부 지움.
        """
        self._buttons_n = buttons_n
        self.pressed = {k: False for k in BUTTONS}
        self.enable_since, self.enable_sent = None, False
        if self.layout_name != "auto":
            name = self.layout_name
        else:
            name = next((n for n, l in LAYOUTS.items() if l["buttons_n"] == buttons_n), None)
        if name is None:
            self.layout = None
            known = ", ".join(f"{n} {l['buttons_n']}개" for n, l in LAYOUTS.items())
            self.get_logger().error(
                f"패드 버튼이 {buttons_n}개 -- 아는 배치가 아님 ({known}). "
                f"번호를 모르면 엉뚱한 버튼이 토크를 넣으므로 **패드를 무시함 (속도 0)**. "
                f"ros2 topic echo /joy 로 보고 layout:=… 이나 button_<이름>:=… 으로 지정할 것")
            return
        table = LAYOUTS[name]
        self.layout = name
        self.axis_index = {n: (self.axis_override[n] if self.axis_override[n] >= 0
                               else table["axes"][n]) for n in AXES}
        self.button_index = {k: (self.button_override[k] if self.button_override[k] >= 0
                                 else table["buttons"][k]) for k in BUTTONS}
        self.digital_axes = set(table.get("digital", ()))
        if table["buttons_n"] != buttons_n:
            self.get_logger().warning(
                f"layout:={name} 은 버튼 {table['buttons_n']}개 배치인데 패드는 {buttons_n}개")
        self.get_logger().info(
            f"패드 배치 {name} (버튼 {buttons_n}개): " + ", ".join(
                f"{k} {v}" for k, v in self.button_index.items())
            + "  축 " + ", ".join(f"{k} {v}" for k, v in self.axis_index.items()))

    def _on_loop(self, msg: DiagnosticArray) -> None:
        if msg.status:
            self.mode, self.mode_at = msg.status[0].message, time.monotonic()

    def _on_policy(self, msg: DiagnosticArray) -> None:
        if msg.status:
            self.stage, self.stage_at = msg.status[0].message, time.monotonic()

    def _torque_on(self) -> bool:
        """제어 노드가 CONTROL 인가. 상태가 낡았으면 아닌 것으로 봄."""
        return self.mode == "control" and time.monotonic() - self.mode_at <= STATUS_STALE_S

    # ---- 패드 읽기 ---------------------------------------------------------
    def _axis(self, index: int) -> float:
        """`Joy.axes[index]`. 칸이 없거나 숫자가 아니면 0. 가운데 흔들림은 잘라냄.

        [-1, 1] 밖이면 그 끝으로 자름 -- 명령이 `max` 를 넘지 않게. NaN/Inf 를 그대로
        내보내면 정책 노드의 관찰에 들어가 추론이 멈춤.
        """
        if self.joy is None or self.layout is None or not 0 <= index < len(self.joy.axes):
            return 0.0
        try:
            v = float(self.joy.axes[index])
        except (TypeError, ValueError):
            return 0.0
        if not math.isfinite(v):
            return 0.0
        v = min(max(v, -1.0), 1.0)
        return 0.0 if abs(v) < self.deadzone else v

    def _button(self, name: str) -> bool:
        """버튼이 눌렸나. 번호가 없거나 범위 밖이면 안 눌린 것으로 봄."""
        if self.joy is None or self.layout is None:
            return False
        index = self.button_index.get(name, -1)
        if not 0 <= index < len(self.joy.buttons):
            return False
        try:
            return bool(self.joy.buttons[index])
        except (TypeError, ValueError):
            return False

    def _swallow(self, where: str, e: Exception) -> None:
        """콜백 안의 예외를 삼키고 **같은 내용은 한 번만** 알림. 노드는 계속 돎.

        패드 노드가 죽으면 B(멈춤)도 같이 죽음. 그래서 무엇이 잘못돼도 죽지 않고, 그 주기는
        속도 0 을 냄 (`_tick`). 로그는 늘 error 수준 하나로만 찍음 (rclpy 의 호출 자리별
        수준 고정 때문).
        """
        key = f"{where}: {type(e).__name__}: {e}"
        if key not in self._swallowed:
            self._swallowed.add(key)
            self.get_logger().error(f"{key} -- 무시하고 계속 돎 (같은 오류는 다시 안 알림)")

    def _edges(self) -> List[str]:
        """이번 주기에 **새로** 눌린 버튼 이름들. 누르고 있는 동안은 한 번만 남."""
        fired = []
        for name in BUTTONS:
            now = self._button(name)
            if now and not self.pressed[name]:
                fired.append(name)
            self.pressed[name] = now
        return fired

    # ---- 20Hz -------------------------------------------------------------
    def _tick(self) -> None:
        try:
            self._tick_body()
        except Exception as e:  # noqa: BLE001 - 죽지 않음. 이 주기는 속도 0
            self._swallow("주기 처리", e)
            if self.joy is None:
                return                  # 패드가 없으면 안 냄 (`_tick_body` 의 설명)
            try:
                self._publish({**self.values, **{n: 0.0 for n in self.velocity_names}})
            except Exception:  # noqa: BLE001
                pass

    def _tick_body(self) -> None:
        if self.stop_reason is not None:
            # 멈추는 중(stop_policy -> disable, 몇 초)에도 살아 있다는 표시로 속도 0 을 계속
            # 냄. 안 내면 control_node·policy_node 가 이 노드가 죽은 것으로 봄
            # (`stop_on_input_loss`, `stop_on_cmd_loss`). 높이는 지금 값 그대로.
            self._publish({**self.values, **{n: 0.0 for n in self.velocity_names}})
            return
        now = time.monotonic()
        dt, self.last_tick = now - self.last_tick, now

        if self.joy is not None and now - self.joy_at > self.joy_timeout_s:
            if not self.warned_joy:
                self.warned_joy = True
                self.get_logger().error(
                    f"/joy 가 {self.joy_timeout_s:g}초 넘게 안 옴 (패드가 끊김) -> 명령을 안 냄. "
                    f"control_node 가 감쇠 후 토크를 끊음. 패드 선·블루투스와 joy_node 를 볼 것")
            self.joy = None
            self.pressed = {k: False for k in BUTTONS}
            self.enable_since, self.enable_sent = None, False
        elif self.joy is not None:
            self.warned_joy = False

        if self.joy is None:
            # 패드가 없으면(아직 안 붙었거나 끊김) **아무것도 안 냄.** 속도 0 을 내면 이
            # 노드가 살아 있어서 control_node 가 조작이 이어지는 줄 알고 토크를 쥔 채로 둠
            # -- 그런데 B 를 누를 패드가 없음. 안 내면 control_node·policy_node 가 0.5초 뒤
            # 끊김으로 보고 감쇠 후 토크를 끊음. 패드가 다시 붙으면 다시 냄.
            return

        held = self._button("deadman")
        for name in self.velocity_names:
            index = self.axis_index.get(name, -1)
            if not held:
                self.values[name] = 0.0      # 데드맨을 떼면 램프 없이 바로 0
                continue
            want = self._axis(index) * self.axes[name].max
            if index in self.digital_axes:
                # 십자키는 0 아니면 ±1 임. 그대로 쓰면 한 번 누르는 것이 곧바로 max 가
                # 되므로, 키보드 조작과 같게 accel/decel 로 올리고 내림.
                self.values[name] = _ramp(self.values[name], want, self.axes[name], dt)
            else:
                self.values[name] = want
        for name in self.height_names:
            # 높이는 0 으로 돌리면 안 됨 (바닥까지 내려가라는 뜻이 됨). RB 를 떼면
            # 지금 값을 그대로 내보내고 십자키만 안 먹게 함.
            a = self.axes[name]
            step = self._axis(self.axis_index.get(name, -1)) * a.accel * dt if held else 0.0
            self.values[name] = min(max(self.values[name] + step, a.range[0]), a.range[1])
        self._publish(self.values)

        self._enable_hold(now)
        for name in self._edges():
            if name == "approach":
                if self._torque_on():
                    self._call("approach")
                else:
                    self.get_logger().warning("A: 토크가 꺼져 있음. 먼저 View 1초 -- 안 보냄")
            elif name == "start_policy":
                if held:
                    # ready 가 아니면 정책 노드가 거절하고 이유를 줌
                    self._call("start_policy")
                else:
                    self.get_logger().warning("Menu: RB 를 같이 누를 것 -- 안 보냄")
            elif name == "stop":
                self.stop_reason = "패드 B"

    def _enable_hold(self, now: float) -> None:
        """View 를 `enable_hold_s` 동안 누르고 있으면 `/huphy/enable` 을 한 번 부름."""
        if not self._button("enable"):
            self.enable_since, self.enable_sent = None, False
            return
        if self.enable_sent:
            return                      # 이번에 누르고 있는 동안 이미 보냄. 떼야 다시 셈
        if self.enable_since is None:
            self.enable_since = now     # 눌리기 시작한 주기
            return
        if now - self.enable_since >= self.enable_hold_s:
            self.enable_sent = True
            self._call("enable")

    # ---- 내보내는 것 -------------------------------------------------------
    def _publish(self, values: Dict[str, float]) -> None:
        if self.cmd_vel_pub is not None:
            msg = Twist()
            msg.linear.x = float(values.get("vx", 0.0))
            msg.linear.y = float(values.get("vy", 0.0))
            msg.angular.z = float(values.get("wz", 0.0))
            self.cmd_vel_pub.publish(msg)
        if self.h_star_pub is not None and "h_star" in values:
            self.h_star_pub.publish(Float64(data=float(values["h_star"])))

    def _call(self, name: str):
        """서비스를 부르고 답을 로그로 남김. 기다리지 않음 -- 타이머가 안 막히게."""
        client = self._triggers[name]
        if not client.service_is_ready():
            self.get_logger().warning(f"/huphy/{name} 서비스가 없음 -- 노드가 떠 있는지 볼 것")
            return None
        future = client.call_async(Trigger.Request())

        def done(f, name=name):
            try:
                r = f.result()
            except Exception as e:  # noqa: BLE001
                self.get_logger().warning(f"/huphy/{name} 실패: {e}")
                return
            # 성공·실패를 **다른 줄**에서 찍음. rclpy 는 한 줄(호출 자리)에서 로그 수준을
            # 바꾸면 ValueError 를 냄 -- 예전에는 info 로만 찍던 이 줄이 처음 거절
            # 응답(정책 중 A -> approach 거절)을 warning 으로 찍다가 노드가 죽었음.
            if r.success:
                self.get_logger().info(f"/huphy/{name}: {r.message}")
            else:
                self.get_logger().warning(f"/huphy/{name} 거절: {r.message}")

        future.add_done_callback(done)
        return future

    def stop_all(self, why: str) -> None:
        """속도 0 -> 정책 끔 -> 토크 끔. 노드는 안 끝냄. **메인 루프에서만** 부름."""
        self.get_logger().info(f"{why} -> stop_policy, disable")
        self._publish({n: 0.0 for n in self.velocity_names})
        for name in ("stop_policy", "disable"):
            future = self._call(name)
            if future is not None:
                rclpy.spin_until_future_complete(self, future, timeout_sec=8.0)
        self.enable_since, self.enable_sent = None, False
        self.last_tick = time.monotonic()
        self.stop_reason = None
        self.get_logger().info("멈춤 끝. 다시 쓰려면 View 1초 -> A -> RB+Menu")

    def close(self) -> None:
        try:
            self._publish({n: 0.0 for n in self.velocity_names})
        except Exception:  # noqa: BLE001 - Ctrl-C 뒤면 이미 컨텍스트가 닫혔을 수 있음
            pass


def main(argv=None) -> None:
    rclpy.init(args=argv)
    node = GamepadNode()
    try:
        while rclpy.ok():
            # 콜백(서비스 응답 등)에서 새어 나온 예외는 spin_once 가 다시 던짐. 여기서
            # 받아 넘김 -- 노드가 죽으면 B(멈춤)도 같이 죽음.
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
                if node.stop_reason is not None:
                    node.stop_all(node.stop_reason)
            except (KeyboardInterrupt, ExternalShutdownException):
                raise
            except Exception as e:  # noqa: BLE001
                node._swallow("spin", e)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        logbridge.stop(node.log_handler)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
