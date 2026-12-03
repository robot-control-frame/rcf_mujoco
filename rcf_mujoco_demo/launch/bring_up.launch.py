"""Bring up the rcf_mujoco demo: MuJoCo simulation, robot state publisher and a sine wave controller."""

from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("rcf_mujoco_demo"),
                    "urdf",
                    "rcf_demo.urdf.xacro",
                ]
            ),
        ]
    )
    robot_description = {"robot_description": ParameterValue(robot_description_content, value_type=str)}

    control_node_parameters = PathJoinSubstitution(
        [
            FindPackageShare("rcf_mujoco_demo"),
            "config",
            "control_node.yaml",
        ]
    )

    control_node = Node(
        package="rcf_mujoco",
        executable="rcf_mujoco",
        parameters=[control_node_parameters, {"use_sim_time": True}],
        output="both",
    )

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    # The MuJoCo hardware publishes /clock, therefore the joint states are simulated time as well.
    # The spawner of this ros2_control version loads a single controller per process, so the sine
    # controller is spawned after the joint state broadcaster has been activated.
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="both",
    )

    sine_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint2_sine_controller",
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="both",
    )

    spawn_broadcaster_after_control_node = RegisterEventHandler(
        OnProcessStart(
            target_action=control_node,
            on_start=[joint_state_broadcaster_spawner],
        )
    )

    spawn_sine_controller_after_broadcaster = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[sine_controller_spawner],
        )
    )

    return LaunchDescription(
        [
            robot_state_pub_node,
            control_node,
            spawn_broadcaster_after_control_node,
            spawn_sine_controller_after_broadcaster,
        ]
    )
