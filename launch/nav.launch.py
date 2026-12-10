from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare

from plate_task.core.config import load_config


def generate_launch_description() -> LaunchDescription:
    cfg = load_config()
    share = FindPackageShare("bio_demo")
    params = PathJoinSubstitution([share, "configs", "nav2.yaml"])
    cam = cfg.robot.wrist_camera
    sim = {"use_sim_time": True}
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("nav2_bringup"), "launch", "navigation_launch.py"])),
            launch_arguments={"params_file": params, "use_sim_time": "true", "autostart": "true"}.items()),
        ComposableNodeContainer(
            name="depth_points", namespace="", package="rclcpp_components", executable="component_container",
            composable_node_descriptions=[ComposableNode(
                package="depth_image_proc", plugin="depth_image_proc::PointCloudXyzNode", name="wrist_points",
                parameters=[sim],
                remappings=[("image_rect", cam.depth_topic), ("camera_info", cam.info_topic),
                            ("points", f"{cam.depth_topic}/points")])]),
    ])
