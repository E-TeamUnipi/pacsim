import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _pkg_file(directory: str, name: str) -> str:
    return os.path.join(get_package_share_directory("pacsim"), directory, name)


def _as_bool(value: str) -> bool:
    return value.strip().lower() in ("1", "true", "yes")


def _resolve_track(track_arg: str) -> str:
    if os.path.isabs(track_arg):
        return track_arg
    return _pkg_file("tracks", track_arg)


def _create_nodes(context):
    track_path = _resolve_track(LaunchConfiguration("track").perform(context).strip())
    discipline = LaunchConfiguration("discipline").perform(context).strip()
    realtime_ratio = float(LaunchConfiguration("realtime_ratio").perform(context))
    enable_lidar = _as_bool(LaunchConfiguration("enable_lidar").perform(context))
    track_frame = LaunchConfiguration("track_frame").perform(context).strip()
    report_file_dir = LaunchConfiguration("report_file_dir").perform(context).strip()
    publish_frequency = float(LaunchConfiguration("publish_frequency").perform(context))
    vehicle_model_config_path = LaunchConfiguration(
        "vehicle_model_config_path"
    ).perform(context).strip() or _pkg_file("config", "vehicleModel.yaml")

    xacro_path = _pkg_file("urdf", "separate_model.xacro")
    robot_description = ParameterValue(Command(["xacro ", xacro_path]), value_type=str)

    pacsim_node = Node(
        package="pacsim",
        namespace="pacsim",
        executable="pacsim_node",
        name="pacsim_node",
        parameters=[
            {
                "use_sim_time": True,
                "track_name": track_path,
                "grip_map_path": _pkg_file("tracks", "gripMap.yaml"),
                "track_frame": track_frame,
                "realtime_ratio": realtime_ratio,
                "enable_lidar": enable_lidar,
                "report_file_dir": report_file_dir,
                "main_config_path": _pkg_file("config", "mainConfig.yaml"),
                "perception_config_path": _pkg_file("config", "perception.yaml"),
                "sensors_config_path": _pkg_file("config", "sensors.yaml"),
                "vehicle_model_config_path": vehicle_model_config_path,
                "lidar_config_path": _pkg_file("config", "lidar.yaml"),
                "discipline": discipline,
            }
        ],
        output="screen",
        emulate_tty=True,
    )

    shutdown_on_pacsim_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=pacsim_node,
            on_exit=[
                LogInfo(msg="PACSim closed"),
                EmitEvent(
                    event=Shutdown(reason="PACSim closed, shutdown whole launchfile")
                ),
            ],
        )
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "publish_frequency": publish_frequency,
                "robot_description": robot_description,
            }
        ],
    )

    return [pacsim_node, shutdown_on_pacsim_exit, robot_state_publisher]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "track",
                default_value="FSG23.yaml",
                description="Track YAML filename in pacsim/tracks or absolute path",
            ),
            DeclareLaunchArgument(
                "discipline",
                default_value="trackdrive",
                description="Competition discipline: autocross, trackdrive, skidpad, acceleration",
            ),
            DeclareLaunchArgument(
                "realtime_ratio",
                default_value="0.999",
                description="Simulation speed ratio relative to wall clock",
            ),
            DeclareLaunchArgument(
                "enable_lidar",
                default_value="false",
                description="Enable simulated 3D LiDAR pointcloud raycasting (flat cone perception stays active)",
            ),
            DeclareLaunchArgument(
                "track_frame",
                default_value="map",
                description="Fixed TF frame published by PACSim",
            ),
            DeclareLaunchArgument(
                "report_file_dir",
                default_value="/tmp",
                description="Output directory for PACSim competition reports",
            ),
            DeclareLaunchArgument(
                "publish_frequency",
                default_value="50.0",
                description="robot_state_publisher joint TF rate in Hz",
            ),
            DeclareLaunchArgument(
                "vehicle_model_config_path",
                default_value="",
                description="Optional vehicle model YAML path (empty = pacsim/config/vehicleModel.yaml)",
            ),
            OpaqueFunction(function=_create_nodes),
        ]
    )
