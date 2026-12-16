from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('arm', default_value='left'),
        DeclareLaunchArgument('arm_selection', default_value='both'),
        DeclareLaunchArgument('namespace', default_value=''),
        DeclareLaunchArgument('ik_backend', default_value='kdl'),
        DeclareLaunchArgument('execution_backend', default_value='csp'),
        DeclareLaunchArgument('joint_trajectory_controller_name', default_value=''),
        DeclareLaunchArgument('left_execution_backend', default_value='csp'),
        DeclareLaunchArgument('right_execution_backend', default_value='csp'),
        DeclareLaunchArgument('left_joint_trajectory_controller_name', default_value='left_joint_trajectory_controller'),
        DeclareLaunchArgument('right_joint_trajectory_controller_name', default_value='right_joint_trajectory_controller'),
        DeclareLaunchArgument('base_frame', default_value='openarmx_body_link0'),
        DeclareLaunchArgument('tool_frame', default_value=''),
        DeclareLaunchArgument('joint_state_topic', default_value='joint_states'),
        DeclareLaunchArgument('max_cartesian_speed', default_value='0.1'),
        DeclareLaunchArgument('max_angular_speed', default_value='0.5'),
        DeclareLaunchArgument('resample_dt', default_value='0.02'),
    ]
    left_node = Node(
        package='openarmx_cartesian_trajectory_adapter',
        executable='cartesian_trajectory_node',
        name='openarmx_cartesian_trajectory_left',
        namespace=LaunchConfiguration('namespace'),
        condition=IfCondition(PythonExpression(["\"", LaunchConfiguration('arm_selection'), "\" in [\"left\", \"both\"]"])),
        output='screen',
        parameters=[{
            'arm': 'left',
            'ik_backend': LaunchConfiguration('ik_backend'),
            'execution_backend': LaunchConfiguration('left_execution_backend'),
            'joint_trajectory_controller_name': LaunchConfiguration('left_joint_trajectory_controller_name'),
            'base_frame': LaunchConfiguration('base_frame'),
            'tool_frame': 'openarmx_left_link7_pico',
            'joint_state_topic': LaunchConfiguration('joint_state_topic'),
            'max_cartesian_speed': LaunchConfiguration('max_cartesian_speed'),
            'max_angular_speed': LaunchConfiguration('max_angular_speed'),
            'resample_dt': LaunchConfiguration('resample_dt'),
        }],
    )
    right_node = Node(
        package='openarmx_cartesian_trajectory_adapter',
        executable='cartesian_trajectory_node',
        name='openarmx_cartesian_trajectory_right',
        namespace=LaunchConfiguration('namespace'),
        condition=IfCondition(PythonExpression(["\"", LaunchConfiguration('arm_selection'), "\" in [\"right\", \"both\"]"])),
        output='screen',
        parameters=[{
            'arm': 'right',
            'ik_backend': LaunchConfiguration('ik_backend'),
            'execution_backend': LaunchConfiguration('right_execution_backend'),
            'joint_trajectory_controller_name': LaunchConfiguration('right_joint_trajectory_controller_name'),
            'base_frame': LaunchConfiguration('base_frame'),
            'tool_frame': 'openarmx_right_link7_pico',
            'joint_state_topic': LaunchConfiguration('joint_state_topic'),
            'max_cartesian_speed': LaunchConfiguration('max_cartesian_speed'),
            'max_angular_speed': LaunchConfiguration('max_angular_speed'),
            'resample_dt': LaunchConfiguration('resample_dt'),
        }],
    )
    return LaunchDescription(arguments + [left_node, right_node])
