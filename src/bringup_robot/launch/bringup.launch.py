"""
Bring up the exoskeleton stack on ros2_control.

    ros2 launch bringup_robot bringup.launch.py                       # mock hardware + RViz
    ros2 launch bringup_robot bringup.launch.py rviz:=false           # headless
    ros2 launch bringup_robot bringup.launch.py teleop:=true          # + joy and input_mapper

hardware_type picks the ros2_control hardware plugin
(see exo_description/urdf/exo.ros2_control.xacro).
Only 'mock' exists so far; 'sim' (MuJoCo) and 'real' (CAN/ODrive) come later.
joint_state_broadcaster is the only publisher of /joint_states.
exo_controller starts active with zero torque; see exo_controller/README.md.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hardware_type = LaunchConfiguration('hardware_type')
    rviz = LaunchConfiguration('rviz')
    use_sim_time = LaunchConfiguration('use_sim_time')
    teleop = LaunchConfiguration('teleop')

    robot_description = ParameterValue(
        Command([
            'xacro ',
            PathJoinSubstitution([FindPackageShare('exo_description'), 'urdf', 'exo.urdf.xacro']),
            ' hardware_type:=', hardware_type,
        ]),
        value_type=str,
    )
    controllers = PathJoinSubstitution(
        [FindPackageShare('bringup_robot'), 'config', 'controllers.yaml'])
    rviz_config = PathJoinSubstitution(
        [FindPackageShare('exo_description'), 'rviz', 'exo.rviz'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'hardware_type', default_value='mock', choices=['mock'],
            description='ros2_control hardware: mock (sim and real are not implemented yet)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false', description='Use /clock from a simulator'),
        DeclareLaunchArgument(
            'teleop', default_value='false',
            description='Start joy_node and input_mapper (gamepad -> /intent, /teleop_cmd)'),

        # Publishes /robot_description (read by the controller manager) and TF from /joint_states.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': use_sim_time}],
            output='screen'),

        Node(
            package='controller_manager',
            executable='ros2_control_node',
            parameters=[controllers, {'use_sim_time': use_sim_time}],
            remappings=[('~/robot_description', '/robot_description')],
            output='screen'),

        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            output='screen'),

        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['exo_controller', '--controller-manager', '/controller_manager'],
            output='screen'),

        Node(
            package='joy',
            executable='joy_node',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(teleop),
            output='screen'),
        Node(
            package='input_mapper',
            executable='input_mapper',
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(teleop),
            output='screen'),

        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(rviz)),
    ])
