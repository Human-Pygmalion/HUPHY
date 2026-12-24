"""작업 기계에서 띄움. SuperMimic 모션 추종 꾸러미의 모션 하나를 재생함.

    ros2 launch huphy_ros tracking.launch.py \
        policy:=$HOME/HUPHY/config/policies/supermimic_track3 motion:=C02

`motion:=` 은 A08 · C02 · B03 중 하나. **기본값 없음** -- 안 주면 노드가 목록을 내고
멈춤. 처음에는 C02 (제자리). A08 은 앞으로 3.5m, B03 은 앞·오른쪽 3.5m 가 비어 있어야 함.

`policy.launch.py` · `motion.launch.py` 와 같은 자리임 -- 셋 중 하나만 띄울 것.

    ros2 service call /huphy/approach std_srvs/srv/Trigger       # 첫 프레임 자세로 가서 기다림
    ros2 service call /huphy/start_policy std_srvs/srv/Trigger   # 정책 켬 (hold_start: 서서 균형)
    ros2 service call /huphy/start_policy std_srvs/srv/Trigger   # 한 번 더: 클립 재생 (play)
    ros2 topic echo /huphy/policy_status                         # phase / frame 확인
    ros2 service call /huphy/stop_policy std_srvs/srv/Trigger    # 감쇠

패드로도 됨 (버튼만): View 1초 토크, A 첫 자세, RB+Menu 정책 켬, RB+Menu 한 번 더 재생, B 멈춤.

    ros2 launch huphy_ros gamepad.launch.py policy:=$HOME/HUPHY/config/policies/supermimic_track3

end_hold:=last_pose      클립이 끝난 뒤 끝 자세로 균형 (기본 first_pose = 첫 자세로 돌아감)
clip_margin_deg:=3.0     목표각을 한계에서 이만큼 더 안쪽으로 자름 (기본 0)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "policy", default_value="config/policies/supermimic_track3"),
        DeclareLaunchArgument("motion", default_value=""),
        DeclareLaunchArgument("end_hold", default_value="first_pose"),
        DeclareLaunchArgument("clip_margin_deg", default_value="0.0"),
        DeclareLaunchArgument("state_stale_ms", default_value="60.0"),
        DeclareLaunchArgument("approach_s", default_value="3.0"),
        Node(
            package="huphy_ros",
            executable="tracking_node",
            name="huphy_tracking",
            parameters=[{
                "policy": LaunchConfiguration("policy"),
                "motion": ParameterValue(LaunchConfiguration("motion"), value_type=str),
                "end_hold": LaunchConfiguration("end_hold"),
                "clip_margin_deg": ParameterValue(
                    LaunchConfiguration("clip_margin_deg"), value_type=float),
                "state_stale_ms": LaunchConfiguration("state_stale_ms"),
                "approach_s": LaunchConfiguration("approach_s"),
            }],
            output="screen",
            emulate_tty=True,
        ),
    ])
