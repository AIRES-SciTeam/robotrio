"""Launch Gazebo, publish the XGO description, and activate its controllers."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "models" / "xgo-lite3" / "model.sdf"
WORLD = ROOT / "scene" / "dynamic.world"
CONTROLLERS = ROOT / "models" / "xgo-lite3" / "config" / "controllers.yaml"


def generate_launch_description():
    description = MODEL.read_text(encoding="utf-8")

    publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="xgo_lite3",
        parameters=[{"robot_description": description, "use_sim_time": True}],
        output="screen",
    )

    clock = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "-r", str(WORLD)],
        condition=UnlessCondition(LaunchConfiguration("headless")),
        output="screen",
    )
    gazebo_server = ExecuteProcess(
        cmd=["gz", "sim", "-r", "-s", str(WORLD)],
        condition=IfCondition(LaunchConfiguration("headless")),
        output="screen",
    )

    spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "forward_position_controller",
            "-c", "/xgo_lite3/controller_manager",
            "--param-file", str(CONTROLLERS),
            "--controller-manager-timeout", "60",
        ],
        output="screen",
    )

    neutral_command = ExecuteProcess(
        cmd=[
            "ros2", "topic", "pub", "--once",
            "/xgo_lite3/forward_position_controller/commands",
            "std_msgs/msg/Float64MultiArray",
            "{data: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]}",
        ],
        output="screen",
    )

    def send_neutral_on_success(event, context):
        return [neutral_command] if event.returncode == 0 else []

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false"),
        publisher,
        clock,
        gazebo,
        gazebo_server,
        spawner,
        RegisterEventHandler(
            OnProcessExit(target_action=spawner, on_exit=send_neutral_on_success)
        ),
    ])
