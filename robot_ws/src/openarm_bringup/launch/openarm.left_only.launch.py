import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, TimerAction, OpaqueFunction
from launch.conditions import UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Only v1.0 supports left_arm:=false, so restrict arm_type here.
V1_ARM_TYPES = {
    "v1.0", "v10", "v1_0", "openarm_v1.0", "openarm_v10", "openarm_v1_0",
}


def resolve_arm_config(arm_type_str: str) -> tuple[str, str]:
    """Resolve the description folder/file for a v1.0 arm_type."""
    if arm_type_str not in V1_ARM_TYPES:
        raise ValueError(
            f"Invalid arm_type: '{arm_type_str}'. openarm.left_only.launch.py "
            f"only supports v1.0 variants ({sorted(V1_ARM_TYPES)}); the "
            f"left_arm/left_arm switches are not implemented for v2.0 yet."
        )
    return "openarm_v1.0", "openarm_v10.urdf.xacro"


def generate_robot_description(context: LaunchContext, description_package,
                               arm_type, use_fake_hardware, left_can_interface,
                               can_fd):
    """Generate the left-arm robot description with xacro."""
    description_package_str = context.perform_substitution(description_package)
    arm_type_str = context.perform_substitution(arm_type)
    use_fake_hardware_str = context.perform_substitution(use_fake_hardware)
    left_can_interface_str = context.perform_substitution(left_can_interface)
    can_fd_str = context.perform_substitution(can_fd)

    folder_name, file_name = resolve_arm_config(arm_type_str)

    xacro_path = os.path.join(
        get_package_share_directory(description_package_str),
        "assets", "robot", folder_name, "urdf", file_name
    )

    return xacro.process_file(
        xacro_path,
        mappings={
            "arm_type": arm_type_str,
            "bimanual": "true",
            "left_arm": "false",   # <-- single arm: body + left arm only
            "left_arm": "true",
            "use_fake_hardware": use_fake_hardware_str,
            "ros2_control": "true",
            "left_can_interface": left_can_interface_str,
            "can_fd": can_fd_str,
        }
    ).toprettyxml(indent="  ")



def robot_nodes_spawner(context: LaunchContext, description_package, arm_type,
                        use_fake_hardware, controllers_file, left_can_interface,
                        can_fd, use_rviz, rviz_config):
    """Start robot_state_publisher, ros2_control_node and (optionally) RViz."""
    robot_description = generate_robot_description(
        context, description_package, arm_type, use_fake_hardware,
        left_can_interface, can_fd,
    )

    controllers_file_str = context.perform_substitution(controllers_file)
    robot_description_param = {"robot_description": robot_description}

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description_param],
    )

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        parameters=[robot_description_param, controllers_file_str],
    )

    nodes = [robot_state_pub_node, control_node]

    if context.perform_substitution(use_rviz).lower() == "true":
        nodes.append(Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="log",
            arguments=["-d", context.perform_substitution(rviz_config)],
        ))

    return nodes


def joint_state_broadcaster_spawner(context: LaunchContext, controllers_file):
    """Spawn joint_state_broadcaster (first, so /joint_states exists early)."""
    del context, controllers_file
    return [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager", "/controller_manager",
            ],
            output="screen",
        ),
    ]


def arm_controller_spawner(context: LaunchContext, robot_controller):
    """Spawn the left arm and left gripper controllers."""
    context_value = context.perform_substitution(robot_controller)
    controller = "left_joint_trajectory_controller"
    if context_value == "forward_position_controller":
        controller = "left_forward_position_controller"
    elif context_value != "joint_trajectory_controller":
        raise ValueError(f"Unknown robot_controller: {context_value}")
    return [
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[controller, "--controller-manager", "/controller_manager"],
            output="screen",
        ),
        Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "left_gripper_controller",
                "--controller-manager", "/controller_manager",
            ],
            output="screen",
        ),
    ]


def generate_launch_description():
    """Generate the launch description for the left-arm-only setup."""
    declared_arguments = [
        DeclareLaunchArgument(
            "description_package",
            default_value="openarm_description",
            description="Description package with robot URDF/xacro files.",
        ),
        DeclareLaunchArgument(
            "arm_type",
            default_value="v10",
            description="Arm type. Only v1.0 variants are supported here.",
        ),
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            description="Use fake hardware (mock_components) instead of the real arm.",
        ),
        DeclareLaunchArgument(
            "robot_controller",
            default_value="joint_trajectory_controller",
            description="left arm controller: joint_trajectory_controller or "
                        "forward_position_controller.",
        ),
        DeclareLaunchArgument(
            "left_can_interface",
            default_value="can0",
            description="CAN interface of the left arm.",
        ),
        DeclareLaunchArgument(
            "can_fd",
            default_value="true",
            description="Use CAN-FD. Set to false for CAN 2.0.",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="openarm_left_controllers.yaml",
            description="Controllers file (the left_* controllers are reused).",
        ),
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Start RViz with the bimanual RViz configuration.",
        ),
    ]

    description_package = LaunchConfiguration("description_package")
    arm_type = LaunchConfiguration("arm_type")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    robot_controller = LaunchConfiguration("robot_controller")
    left_can_interface = LaunchConfiguration("left_can_interface")
    can_fd = LaunchConfiguration("can_fd")
    controllers_file = LaunchConfiguration("controllers_file")
    use_rviz = LaunchConfiguration("use_rviz")

    controllers_file_path = PathJoinSubstitution(
        [FindPackageShare("openarm_bringup"), "config", "controllers",
         controllers_file]
    )
    rviz_config = PathJoinSubstitution(
        [FindPackageShare(description_package), "rviz", "bimanual.rviz"]
    )

    robot_nodes_spawner_func = OpaqueFunction(
        function=robot_nodes_spawner,
        args=[description_package, arm_type, use_fake_hardware,
              controllers_file_path, left_can_interface, can_fd,
              use_rviz, rviz_config]
    )

    joint_state_broadcaster_spawner_func = OpaqueFunction(
        function=joint_state_broadcaster_spawner,
        args=[controllers_file_path]
    )

    arm_controller_spawner_func = OpaqueFunction(
        function=arm_controller_spawner,
        args=[robot_controller]
    )

    # MIT 系数/力矩控制器：只加载、不激活，等回零结束、臂自然垂下后再用
    # `ros2 control switch_controllers --activate ...` 手动切换。
    # 真机 OpenArmHW 才导出 stiffness/damping/effort；mock/gz 不导出，
    # 所以用 UnlessCondition 在 use_fake_hardware:=true 时跳过，避免 spawner
    # 报 "command interface ... is not available"。
    extra_controller_names = [
        "left_stiffness_controller",
        "left_damping_controller",
        "left_forward_effort_controller",
    ]
    extra_spawner_actions = [
        TimerAction(
            # 串行加载：controller_manager 在 load/activate 期间会锁资源，
            # 并发 spawner 会超时（与上面 arm_controller 的注释同理）。
            period=5.0 + i,
            actions=[
                Node(
                    package="controller_manager",
                    executable="spawner",
                    arguments=[
                        name,
                        "--controller-manager", "/controller_manager",
                        "--inactive",
                    ],
                    output="screen",
                    condition=UnlessCondition(use_fake_hardware),
                )
            ],
        )
        for i, name in enumerate(extra_controller_names)
    ]

    return LaunchDescription(
        declared_arguments + [
            robot_nodes_spawner_func,
            # Serialise the spawners: the controller_manager locks its resources
            # while (un)loading a controller, so concurrent spawners time out.
            TimerAction(period=2.0, actions=[joint_state_broadcaster_spawner_func]),
            TimerAction(period=4.0, actions=[arm_controller_spawner_func]),
            *extra_spawner_actions,
        ]
    )
