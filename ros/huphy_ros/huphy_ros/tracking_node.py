"""SuperMimic 모션 추종 노드 — 작업 기계에서 돎. 꾸러미의 모션 하나를 재생함.

    ros2 run huphy_ros tracking_node --ros-args \\
        -p policy:=config/policies/supermimic_track3 -p motion:=C02
    ros2 launch huphy_ros tracking.launch.py \\
        policy:=$HOME/HUPHY/config/policies/supermimic_track3 motion:=C02

`motion_node` 와 **같은 자리, 같은 서비스·토픽**임. 다른 것은 셋.

    1. 정책 하나에 모션이 여럿 (A08, C02, B03). `motion:=` 으로 고름 -- **기본값 없음**.
       A08·B03 은 앞으로 3.5m 를 걸어가는 모션이라 실수로 뜨면 안 됨
    2. 자세 쿼터니언을 씀 (`/huphy/imu` 의 `orientation`). 중력방향 토픽은 안 씀
    3. 정책이 도는 동안 단계(`phase`)가 셋이고, `start_policy` 를 **두 번** 부름

## 단계

    꺼짐      아무것도 안 냄
    접근      지금 자세에서 클립 첫 프레임 자세로 approach_s 초 동안 보간
    대기      그 자세를 고정 목표각으로 계속 냄 (정책 안 씀)
    정책      신경망이 냄. 안에서 셋으로 나뉨 (`policy_status` 의 `phase`)
                hold_start  클립 첫 자세로 서서 균형. **정책이 제어함** (고정 자세 아님)
                play        클립을 한 주기에 한 프레임씩 따라감
                hold_end    클립이 끝남. 첫 자세로 돌아가 균형 (end_hold:=last_pose 면 끝 자세)

    /huphy/approach       꺼짐 -> 접근. approach_s 가 지나면 저절로 대기
    /huphy/start_policy   대기 -> 정책(hold_start).  한 번 더: hold_start -> play
    /huphy/stop_policy    어디서든 꺼짐 -> 목표각을 안 냄 -> 모션보드가 감쇠 후 토크를 끊음

**`start_policy` 를 두 번 부르는 이유:** 릴리스 절차(꾸러미 `RELEASE_README.md` 6절)가
"발이 바닥에 닿아 체중이 실린 뒤 정책을 켜고, `hold_start` 로 3초 이상 서 있는지 본 뒤
재생" 임. 서 있는 동안 떨거나 한쪽으로 밀려가면 재생하지 말고 멈춰야 함. 그래서 정책
켜기와 재생을 나눔. 패드는 RB+Menu 를 한 번 더 누르면 됨.

**끝(`hold_end`)에서 꺼지지 않음.** 정책이 계속 균형을 잡음. 멈출 때는 로봇을 잡거나
호이스트로 받친 뒤 `stop_policy`.

단계 이름(`stage`)은 `motion_node` 와 같게 `running` 하나로 냄 -- `log_node` 가
`running` 동안 쌓으므로 hold_start ~ hold_end 가 한 파일에 들어감.

## 쿼터니언

`control_node` 가 `/huphy/imu` 의 `orientation` 에 (w, x, y, z) 를 넣음 (EBIMU). 센서가
자세를 안 주면 `orientation_covariance[0] = -1` 이고, 이 노드는 정책을 켜지 않음.
요(yaw) 기준은 아무 값이어도 됨 -- `start_policy` 때의 요를 클립의 시작 방향으로 맞춤.

## 명령 토픽은 생존 신호로만 씀

`motion_node` 와 같음. `cmd_vel`·`h_star` 의 값은 안 보고, 한 번 받은 뒤
`cmd_timeout_s` 넘게 끊기면 멈춤 (`stop_on_cmd_loss`).
"""

from __future__ import annotations

import time
from pathlib import Path
from typing import Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from huphy_ros_interfaces.msg import PolicyInfo, PolicyRow
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64
from std_srvs.srv import Trigger

from huphy.control import tracking
from huphy.scripts.selftest import approach

from . import convert, logbridge
from .freshness import POLICY_STATE_STALE_S, Freshness

STATUS_HZ = 5.0

OFF, APPROACH, READY, RUNNING = "off", "approach", "ready", "running"
"""단계. `policy_status` 의 `stage` 에 그대로 나감. 정책 안의 단계는 `phase`."""

INFO_QOS = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)


class TrackingNode(Node):
    def __init__(self) -> None:
        super().__init__("huphy_tracking")
        self.log_handler = logbridge.forward(self.get_logger())

        self.declare_parameter("policy", "")
        self.declare_parameter("motion", "")
        self.declare_parameter("end_hold", "first_pose")
        self.declare_parameter("clip_margin_deg", 0.0)
        self.declare_parameter("state_stale_ms", POLICY_STATE_STALE_S * 1000.0)
        self.declare_parameter("approach_s", 3.0)
        self.declare_parameter("cmd_timeout_s", 0.5)
        self.declare_parameter("stop_on_cmd_loss", True)

        folder = self.get_parameter("policy").value
        if not folder:
            raise SystemExit("policy 파라미터에 꾸러미 폴더를 줄 것 (config/policies/supermimic_track3)")
        motion = str(self.get_parameter("motion").value)
        try:
            names = tracking.motion_names(Path(folder))
        except (tracking.TrackingError, OSError) as e:
            raise SystemExit(f"{e}") from e
        if not motion:
            raise SystemExit(
                f"motion 파라미터로 모션을 고를 것: {names}. 기본값 없음 -- "
                f"걷는 모션(A08·B03)이 실수로 뜨지 않게 함. 처음이면 C02")
        try:
            self.tracker = tracking.load(
                Path(folder), motion,
                clip_margin_deg=float(self.get_parameter("clip_margin_deg").value),
                end_hold=str(self.get_parameter("end_hold").value))
        except (tracking.TrackingError, ValueError, OSError) as e:
            raise SystemExit(f"{e}") from e
        t = self.tracker

        self.hz = t.hz
        self.approach_s = float(self.get_parameter("approach_s").value)
        self.cmd_timeout_s = float(self.get_parameter("cmd_timeout_s").value)
        self.stop_on_cmd_loss = bool(self.get_parameter("stop_on_cmd_loss").value)
        self._cmd_at: Optional[float] = None
        """마지막 명령 토픽 시각. 값은 안 씀. `None` 이면 한 번도 안 옴 -- 안 멈춤."""
        stale_s = float(self.get_parameter("state_stale_ms").value) / 1000.0
        self.joints = Freshness(stale_s)
        self.imu = Freshness(stale_s)
        """(자이로 rad/s, 쿼터니언 또는 None)."""

        self.stage = OFF
        self.started_at: Optional[float] = None
        self.approach_motion = None
        self.hold_pose: dict = {}
        self.emitted = 0
        self._row_t0: Optional[float] = None

        self.targets_pub = self.create_publisher(
            JointState, "/huphy/joint_targets", qos_profile_sensor_data)
        self.status_pub = self.create_publisher(DiagnosticArray, "/huphy/policy_status", 10)
        self.info_pub = self.create_publisher(PolicyInfo, "/huphy/debug/policy_info", INFO_QOS)
        self.row_pub = self.create_publisher(
            PolicyRow, "/huphy/debug/policy_row", qos_profile_sensor_data)
        self.info_pub.publish(PolicyInfo(
            policy=t.name,
            checkpoint=t.motion,
            hz=self.hz,
            approach_s=self.approach_s,
            obs_names=list(t.obs_names),
            joint_names=list(t.order),
        ))
        self.create_subscription(
            JointState, "/huphy/joint_states", self._on_joints, qos_profile_sensor_data)
        self.create_subscription(Imu, "/huphy/imu", self._on_imu, qos_profile_sensor_data)
        self.create_subscription(Twist, "/huphy/cmd_vel", self._on_input, 10)
        self.create_subscription(Float64, "/huphy/h_star", self._on_input, 10)
        self.create_service(Trigger, "/huphy/approach", self._on_approach)
        self.create_service(Trigger, "/huphy/start_policy", self._on_start)
        self.create_service(Trigger, "/huphy/stop_policy", self._on_stop)

        self.create_timer(1.0 / self.hz, self._tick)
        self.create_timer(1.0 / STATUS_HZ, self._publish_status)
        self.get_logger().info(
            f"{t.name}  모션 {t.motion} ({t.frames}프레임 {t.duration_s:.2f}초)  "
            f"{self.hz:.0f}Hz  자가 점검 {t.selftest_error:.1e}  끝난 뒤 {t.end_hold}  "
            f"가중치 {t.folder / t.contract['policy']['onnx']}  — approach 를 기다림")

    # ---- 구독 ---------------------------------------------------------------
    def _on_joints(self, msg: JointState) -> None:
        """위치와 **속도** 둘 다 씀. 관찰에 관절 속도 24칸이 있음."""
        try:
            self.joints.put(convert.arrays_to_observation(msg.name, msg.position, msg.velocity))
        except ValueError as e:
            self.get_logger().warning(f"관절 상태를 버림: {e}")

    def _on_imu(self, msg: Imu) -> None:
        gyro = (msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z)
        quat = None
        if msg.orientation_covariance[0] != -1.0:
            o = msg.orientation
            quat = (o.w, o.x, o.y, o.z)
        self.imu.put((gyro, quat))

    def _on_input(self, msg) -> None:
        del msg
        self._cmd_at = self._now()

    def _check_cmd_source(self) -> None:
        """조작 노드가 죽었으면 멈춤. `motion_node` 의 같은 이름 함수와 같은 규칙."""
        if not self.stop_on_cmd_loss or self._cmd_at is None or self.stage == OFF:
            return
        silent = self._now() - self._cmd_at
        if silent <= self.cmd_timeout_s:
            return
        self._cmd_at = None
        was = self.stage
        self._stop()
        self.get_logger().error(
            f"명령 토픽(cmd_vel/h_star)이 {silent:.2f}초째 안 옴 -- 조작 노드가 죽었을 "
            f"수 있음. 멈춤 ({was} -> off). 목표각을 안 냄 -> 모션보드가 감쇠 후 토크를 끊음")

    def _imu_now(self) -> Tuple[Optional[tuple], Optional[tuple], str]:
        """(자이로, 쿼터니언, 이유). 못 쓰면 앞 둘이 None 이고 이유가 있음."""
        value, fresh = self.imu.take()
        if not fresh or value is None:
            return None, None, f"IMU 가 없거나 낡음 (나이 {self.imu.age():.3f}초)"
        gyro, quat = value
        if quat is None:
            return None, None, (
                "/huphy/imu 에 자세(orientation)가 없음 -- 이 정책은 쿼터니언이 필요함. "
                "IMU output 에 quat 이 있는지 볼 것 (huphy-imu)")
        return gyro, quat, ""

    # ---- 서비스 -------------------------------------------------------------
    def _on_approach(self, request, response):
        """꺼짐·대기 -> 접근. 지금 자세에서 **클립 첫 프레임 자세**로."""
        del request
        if self.stage == RUNNING:
            response.success, response.message = False, "정책이 도는 중. stop_policy 로 먼저 끌 것"
            return response
        observation, fresh = self.joints.take()
        if not fresh:
            response.success, response.message = False, (
                f"관절 상태가 없거나 낡음 (나이 {self.joints.age():.3f}초). "
                f"control_node 가 떠 있는지 볼 것")
            return response
        start = {n: float(observation.get(f"{n}.pos", 0.0)) for n in self.tracker.order}
        self.hold_pose = self.tracker.start_pose_deg
        self.approach_motion = approach(self.hold_pose, start, self.approach_s)
        self.stage = APPROACH
        self.started_at = self._now()
        self._publish_status()
        far = max(abs(self.hold_pose[j] - start[j]) for j in self.tracker.order)
        self.get_logger().info(
            f"{self.tracker.motion} 첫 프레임 자세로 {self.approach_s:.1f}초 동안 감 "
            f"(지금 자세에서 최대 {far:.1f}도)")
        response.success, response.message = True, "접근 시작"
        return response

    def _on_start(self, request, response):
        """대기 -> 정책(hold_start). 정책 중 hold_start 에서 한 번 더 -> play."""
        del request
        t = self.tracker
        if self.stage == RUNNING:
            if t.phase != "hold_start":
                response.success, response.message = False, (
                    f"이미 {t.phase} 임. 다시 하려면 stop_policy -> approach -> start_policy")
                return response
            t.start()
            self.get_logger().info(
                f"클립 재생 -- {t.motion} {t.frames}프레임 {t.duration_s:.2f}초. "
                f"끝나면 {'첫 자세로 돌아가' if t.end_hold == 'first_pose' else '끝 자세로'} 균형")
            self._publish_status()
            response.success, response.message = True, "클립 재생"
            return response
        if self.stage != READY:
            response.success, response.message = False, (
                f"지금 단계가 {self.stage} 임. approach 로 기준 자세에 간 뒤 부를 것")
            return response
        _, quat, why = self._imu_now()
        if quat is None:
            response.success, response.message = False, why
            self.get_logger().error(f"정책을 안 켬: {why}")
            return response
        t.reset(quat)
        self._row_t0 = None
        self.stage = RUNNING
        self.started_at = self._now()
        self._publish_status()
        self.get_logger().info(
            "정책 켬 -- hold_start (첫 자세로 서서 균형). 3초 이상 보고 괜찮으면 "
            "start_policy 를 한 번 더 -> 클립 재생")
        response.success, response.message = True, "hold_start. 한 번 더 부르면 재생"
        return response

    def _stop(self) -> None:
        self.stage = OFF
        self.approach_motion = None
        self.hold_pose = {}
        self._row_t0 = None
        self._publish_status()

    def _on_stop(self, request, response):
        del request
        was = self.stage
        self._stop()
        self.get_logger().info(f"멈춤 ({was} -> {OFF}). 목표각을 안 냄 -> 모션보드가 감쇠")
        response.success, response.message = True, f"{was} -> {OFF}"
        return response

    # ---- 한 주기 ------------------------------------------------------------
    def _tick(self) -> None:
        self._check_cmd_source()
        if self.stage == OFF:
            return
        observation, fresh = self.joints.take()
        if not fresh:
            self.get_logger().warning(
                f"관절 상태가 {self.joints.stale_s * 1000:.0f}ms 넘게 안 옴. 목표각을 안 냄")
            return
        elapsed = self._now() - (self.started_at or self._now())
        if self.stage == APPROACH:
            if elapsed < self.approach_s:
                self._emit(self.approach_motion(elapsed, observation))
                return
            self.stage = READY
            self._publish_status()
            self.get_logger().info(
                "첫 프레임 자세 도착. 붙잡고 기다림 -- start_policy 로 정책 켜기 (hold_start)")
        if self.stage == READY:
            self._emit(dict(self.hold_pose))
            return

        gyro, quat, why = self._imu_now()
        if quat is None:
            self.get_logger().warning(f"{why}. 목표각을 안 냄")
            return
        before = self.tracker.phase
        outside = self.tracker.outside_linkage_table
        try:
            targets = self.tracker.step(observation, gyro, quat)
        except Exception as e:                # noqa: BLE001
            self.get_logger().warning(f"추론을 건너뜀: {e}")
            return
        self._emit(targets)
        if self.tracker.outside_linkage_table > outside:
            # 멈추는 것은 사람이 함 -- 여기서 끊으면 감쇠로 들어가 그 자리에서 주저앉음
            self.get_logger().error(
                "크랭크각이 링키지 표 밖임 (outside_linkage_table "
                f"{self.tracker.outside_linkage_table}). 수동 관절 추정이 틀림 -- 로봇을 받치고 멈출 것",
                throttle_duration_sec=1.0)
        if self.row_pub is not None and self.row_pub.get_subscription_count() > 0:
            self._publish_row(targets, observation)
        after = self.tracker.phase
        if before == "play" and after == "hold_end":
            self._publish_status()
            self.get_logger().info(
                f"클립 끝 (프레임 {self.tracker.frame}). {self.tracker.end_hold} 로 균형을 계속 "
                f"잡음 -- 멈출 때는 로봇을 받치고 stop_policy")

    def _publish_row(self, targets, observation) -> None:
        obs = self.tracker.last_obs
        if obs is None:
            return
        now = time.monotonic()
        if self._row_t0 is None:
            self._row_t0 = now
        try:
            msg = PolicyRow()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.t = now - self._row_t0
            msg.obs = [float(v) for v in obs]
            msg.action = [float(v) for v in self.tracker.last_action]
            msg.target_deg = [float(targets.get(j, float("nan"))) for j in self.tracker.order]
            msg.measured_deg = [
                float(observation.get(f"{j}.pos", float("nan"))) for j in self.tracker.order]
            self.row_pub.publish(msg)
        except Exception as e:                # noqa: BLE001
            self.row_pub = None
            self.get_logger().error(f"기록 발행 실패. 기록만 끔 (정책은 계속 돎): {e}")

    def _emit(self, targets) -> None:
        names, position = convert.targets_to_arrays(targets, self.tracker.order)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name, msg.position = names, position
        self.targets_pub.publish(msg)
        self.emitted += 1

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_status(self) -> None:
        t = self.tracker
        running = self.stage == RUNNING
        pairs = {
            "stage": self.stage,
            "phase": t.phase if running else "-",
            "motion": t.motion,
            "frame": str(t.frame if running else -1),
            "frames": str(t.frames),
            "progress": f"{t.frame / max(1, t.frames - 1):.3f}" if running else "0.000",
            "outside_linkage_table": str(t.outside_linkage_table),
            "clipped_targets": str(t.clipped_targets),
            "joint_age_s": f"{self.joints.age():.3f}",
            "imu_age_s": f"{self.imu.age():.3f}",
            "joint_stale_count": str(self.joints.stale_count),
            "emitted": str(self.emitted),
        }
        status = DiagnosticStatus()
        status.name = "huphy/policy"
        status.hardware_id = t.name
        status.level = DiagnosticStatus.OK if running else DiagnosticStatus.WARN
        status.message = self.stage
        status.values = [KeyValue(key=k, value=v) for k, v in pairs.items()]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [status]
        self.status_pub.publish(array)


def main(argv=None) -> None:
    rclpy.init(args=argv)
    node = TrackingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        logbridge.stop(node.log_handler)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
