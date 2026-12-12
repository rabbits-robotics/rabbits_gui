"""
gamma の Command（マイコンがモータに出している指令）と Actual（フィードバック）の 2 体を rviz に出す.

前提: /motor_joint_states（bridge の joint_states をリマップしたもの = Actual）、
/motor_commands（Command）、/imu/data が外から来る（bringup の gamma.launch.py /
gamma_sim.launch.py）。bridge はここでは起動しない。
Actual のトピックは actual_topic で変えられる（リマップしていない bridge なら /joint_states）。
  command 名前空間: ミキサー（/motor_commands → /command/joint_states、
                    base_footprint → command/base_link の TF）
                    + robot_state_publisher（frame_prefix command/）
  actual 名前空間:  ミキサー（/motor_joint_states → /actual/joint_states、TF は出さない）
                    + robot_state_publisher（frame_prefix actual/）
  imu_footprint_node: IMU の傾きで base_footprint → actual/base_link の TF
  rviz2（rviz:=false で起動しない）
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import (
    Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution)
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    linkage_config = os.path.join(
        get_package_share_directory('rabbits_description'), 'config', 'gamma_linkage.yaml')
    gui_config = os.path.join(
        get_package_share_directory('rabbits_gui'), 'config', 'gamma.yaml')
    default_rviz = os.path.join(
        get_package_share_directory('rabbits_gui'), 'rviz', 'gamma.rviz')

    args = [
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='rviz2 を起動する（false なら TF と joint_states だけ出す）'),
        DeclareLaunchArgument(
            'rviz_config', default_value=default_rviz, description='rviz2 の設定ファイル'),
        DeclareLaunchArgument(
            'actual_topic', default_value='/motor_joint_states',
            description='Actual にするモータのフィードバックのトピック'),
    ]

    xacro_path = PathJoinSubstitution([
        FindPackageShare('rabbits_description'), 'urdf', 'gamma', 'gamma.xacro'])
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_path]), value_type=str)

    def robot(namespace, motor_topic, publish_footprint):
        # ミキサー（脚の派生関節 + 首の 0 埋め）と robot_state_publisher の 1 組
        return GroupAction([
            PushRosNamespace(namespace),
            Node(
                package='rabbits_description',
                executable='linkage_state_publisher',
                name='linkage_state_publisher',
                output='screen',
                parameters=[linkage_config, {
                    'base_frame': namespace + '/base_link',
                    'publish_footprint': publish_footprint,
                }],
                remappings=[('motor_joint_states', motor_topic)],
            ),
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                output='both',
                parameters=[{
                    'robot_description': robot_description,
                    'frame_prefix': namespace + '/',
                }],
            ),
        ])

    command = robot('command', '/motor_commands', True)
    actual = robot('actual', LaunchConfiguration('actual_topic'), False)

    imu_footprint = Node(
        package='rabbits_gui',
        executable='imu_footprint_node',
        name='imu_footprint_node',
        output='screen',
        parameters=[gui_config, linkage_config],
        remappings=[('imu/data', '/imu/data'), ('joint_states', '/actual/joint_states')],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(args + [command, actual, imu_footprint, rviz_node])
