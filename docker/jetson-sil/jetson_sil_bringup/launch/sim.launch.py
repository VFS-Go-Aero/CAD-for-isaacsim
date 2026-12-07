"""Start the vehicle stack against Isaac Sim and ArduPilot SITL.

Same nodes as visual-obstacle-detection's launch_all.launch.py. The wrapper
opens the simulator stream instead of a USB camera, and MAVROS dials SITL
instead of /dev/ttyACM0. The detection package is not modified.
"""

import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter, SetRemap


def _source(path: str):
    return AnyLaunchDescriptionSource(path)


def _zed_launch() -> str:
    return os.path.join(
        get_package_share_directory("zed_wrapper"),
        "launch",
        "zed_camera.launch.py",
    )


def _override_yaml() -> str:
    return os.path.join(
        get_package_share_directory("jetson_sil_bringup"),
        "config",
        "sim_zed.yaml",
    )


def _camera(name: str, port: LaunchConfiguration) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        launch_description_source=_source(_zed_launch()),
        launch_arguments={
            "camera_name": name,
            "camera_model": LaunchConfiguration("camera_model"),
            "sim_mode": "true",
            "sim_address": LaunchConfiguration("sim_address"),
            "sim_port": port,
            "use_sim_time": LaunchConfiguration("use_sim_time"),
            "publish_tf": "false",
            "publish_map_tf": "false",
            "enable_ipc": "false",
            "ros_params_override_path": _override_yaml(),
        }.items(),
    )


def _base_link(name: str, child: str) -> Node:
    # Placeholder extrinsics from the vehicle's multi_zed.launch.py.
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name=name,
        arguments=[
            "0.1524", "0.0", "-0.127",
            "0.0", "0.0", "0.0",
            "base_link",
            child,
        ],
    )


def _bag_record() -> ExecuteProcess:
    # One directory per container start. The host mount keeps it after --rm.
    bag_dir = os.path.join("/sil_bags", "avoidance_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
    return ExecuteProcess(
        condition=IfCondition(LaunchConfiguration("record_bag")),
        cmd=[
            "bash",
            "-lc",
            "mkdir -p /sil_bags && exec ros2 bag record -o "
            + bag_dir
            + " /obstacle_distance_3d/send /clock /tf /tf_static",
        ],
        output="screen",
    )


def generate_launch_description() -> LaunchDescription:
    mavros_launch = os.path.join(
        get_package_share_directory("mavros"),
        "launch",
        "apm.launch",
    )
    obstacle_launch = os.path.join(
        get_package_share_directory("visual_obstacle_detection"),
        "launch",
        "visual_obstacle_detection.launch.py",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "fcu_url",
                default_value="tcp://127.0.0.1:5762",
                description="MAVROS connection. SITL listens here; the vehicle uses /dev/ttyACM0:115200.",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Stamp messages from the relayed Isaac Sim /clock.",
            ),
            DeclareLaunchArgument(
                "clock_port",
                default_value="39001",
                description="UDP port for the host sim-clock relay.",
            ),
            DeclareLaunchArgument(
                "sim_address",
                default_value="127.0.0.1",
                description="Isaac Sim ZED stream address.",
            ),
            DeclareLaunchArgument(
                "zed1_port",
                default_value="30000",
                description="Stream port for the nose camera.",
            ),
            DeclareLaunchArgument(
                "camera_model",
                default_value="zedx",
                description="ZED camera model passed to the wrapper.",
            ),
            DeclareLaunchArgument(
                "record_bag",
                default_value="true",
                description="Record obstacle messages, /clock, and tf under /sil_bags.",
            ),
            Node(
                package="jetson_sil_bringup",
                executable="clock_relay.py",
                name="sil_clock_relay",
                parameters=[{"use_sim_time": False, "port": LaunchConfiguration("clock_port")}],
            ),
            SetParameter(name="use_sim_time", value=True),
            IncludeLaunchDescription(
                launch_description_source=_source(mavros_launch),
                launch_arguments={
                    "fcu_url": LaunchConfiguration("fcu_url"),
                }.items(),
            ),
            _camera("zed1", LaunchConfiguration("zed1_port")),
            _base_link("base_to_zed1_tf", "zed1_camera_link"),
            # This MAVROS build's 3D plugin subscribes to /obstacle_distance_3d/send.
            # The unmodified detector still publishes /mavros/obstacle_distance_3d/send.
            SetRemap(
                src="/mavros/obstacle_distance_3d/send",
                dst="/obstacle_distance_3d/send",
            ),
            IncludeLaunchDescription(
                launch_description_source=_source(obstacle_launch),
            ),
            _bag_record(),
        ]
    )
