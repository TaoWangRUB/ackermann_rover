from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

ARGUMENTS = [
    DeclareLaunchArgument('namespace', default_value='',
                          description='Robot namespace'),
    DeclareLaunchArgument('use_stamped', default_value='true',
                          choices=['true', 'false'],
                          description='Whether to use stamped messages for the controller input (e.g., /cmd_vel vs /cmd_vel_unstamped). If true, the controller will expect stamped messages and will publish TF frames with timestamps. If false, the controller will use unstamped messages and publish TF frames without timestamps.'),  
]


def generate_launch_description():
    pkg_control = get_package_share_directory('description_robot')

    namespace = LaunchConfiguration('namespace')
    use_stamped = LaunchConfiguration('use_stamped')

    control_params_file = PathJoinSubstitution(
        [pkg_control, 'config', 'ackermann_controller.yaml'])

    # Joint state broadcaster
    # This node is responsible for publishing the joint states of the robot
    # It is a part of the ros2_control framework
    # and is used to publish the joint states of the robot to the /joint_states topic
    # It is required for the robot to be able to move
    # and to be able to visualize the robot in RViz
    joint_state_controller_node = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        arguments=['joint_state_broadcaster', 
                   '--controller-manager', 'controller_manager',
                   '--controller-manager-timeout', '60',
                   '--switch-timeout', '60'  # seconds
                   ],
        output='screen',
    )
    
    # Ackermann steering controller (stamped cmd input)
    ackermann_controller_stamped_node = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        arguments=[
            'ackermann_steering_controller',
            '--param-file', control_params_file,
            '--controller-ros-args', 
            '-r /ackermann_steering_controller/reference:=/cmd_vel',
        ],
        output='screen',
        condition=IfCondition(use_stamped),
    )

    # Ackermann steering controller (unstamped cmd input)
    ackermann_controller_unstamped_node = Node(
        package='controller_manager',
        executable='spawner',
        namespace=namespace,
        arguments=[
            'ackermann_steering_controller',
            '--param-file', control_params_file,
            '--controller-ros-args',
            '--ros-args --remap /ackermann_steering_controller/reference_unstamped:=/cmd_vel',
        ],
        output='screen',
        condition=UnlessCondition(use_stamped),
    )

    # Start the Ackermann steering controller once the joint state broadcaster's spawner has exited.
    ackermann_controller_callback = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_controller_node,
            on_exit=[ackermann_controller_stamped_node, ackermann_controller_unstamped_node],
        )
    )

    ld = LaunchDescription(ARGUMENTS)
    ld.add_action(joint_state_controller_node)
    ld.add_action(ackermann_controller_callback)

    return ld