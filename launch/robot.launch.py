from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from plate_task.core.config import load_config

CONTROLLERS = ["joint_state_broadcaster", "manipulator_controller", "gripper_controller"]


def include(package: str, launch_file: str) -> IncludeLaunchDescription:
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", launch_file])),
        launch_arguments={"use_sim_time": "true", "gui": "false"}.items())


def generate_launch_description() -> LaunchDescription:
    spawner = Node(package="controller_manager", executable="spawner", output="screen",
                   arguments=CONTROLLERS + ["--controller-manager", "/controller_manager",
                                            "--controller-manager-timeout", "120", "--unload-on-kill"],
                   parameters=[{"use_sim_time": True}])
    cfg = load_config()
    sim = {"use_sim_time": True}
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        include("scout_mini_piper_description", "description.launch.py"),
        spawner,
        include("scout_mini_piper_moveit", "move_group.launch.py"),
        Node(package="bio_demo", executable="ground_truth_localizer", name="ground_truth_localizer", output="screen"),
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen",
             parameters=[{**sim, "yaml_filename": str(cfg.path(cfg.scene.occupancy_map.yaml)),
                          "frame_id": cfg.scene.frames.map, "topic_name": "map"}]),
        Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_map",
             parameters=[{**sim, "autostart": True, "node_names": ["map_server"]}]),
        Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
             arguments=["-d", PathJoinSubstitution([FindPackageShare("bio_demo"), "configs", "bio_demo.rviz"])],
             parameters=[sim], condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
