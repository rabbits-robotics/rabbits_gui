"""
動いている gamma を rviz でリアルタイムに見る: Command / Actual の 2 体 + グラフ + テキスト + 入力パネル.

前提: 機体の上位コントローラ（rabbits_bringup の gamma.launch.py、rviz:=false）が出すトピックが、
同じネットワークと同じ ROS_DOMAIN_ID で届いている。bridge はここでは起動しない。
記録した bag を、付け替えなしでそのまま流したもの（ros2 bag play <bag>）でも動く。

  gamma_rviz.launch.py（rviz:=false、actual_topic:=/joint_states）:
      ミキサー × 2、robot_state_publisher × 2、imu_footprint_node
  motor_plot_node: モータごとの effort と温度 → plot/<短い名前>/...（rviz の Plotter2D が描く）
  status_text_node: モード・HP・熱量 → status_text（rviz の文字表示が描く）
  static_transform_publisher × 2: odom → base_position → base_footprint を原点に固定する
                                  （fixed_origin:=false で起動しない）
  rviz2: rviz/gamma_live.rviz（グラフ、テキスト、入力パネル InputPanel、床の上の軌跡）。
         グラフ、テキスト、軌跡の表示は jsk_rviz_plugins が要る

全ノードを実時間で動かす。ここでは床の上の位置を出さない（モデルは原点に置いたまま）。
床の上を動かすときは、fixed_origin:=false にして、odom → base_position → base_footprint の TF を
外から出す（rabbits_bringup の gamma_live.launch.py が、odometry_node を一緒に起動する）。
rviz2 を閉じたら launch 全体を終える。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('rabbits_gui')
    default_rviz = os.path.join(share, 'rviz', 'gamma_live.rviz')
    gui_config = os.path.join(share, 'config', 'gamma.yaml')

    args = [
        DeclareLaunchArgument(
            'rviz_config', default_value=default_rviz, description='rviz2 の設定ファイル'),
        DeclareLaunchArgument(
            'fixed_origin', default_value='true',
            description='モデルを原点に固定する（false なら、床の上の位置の TF を外から出す）'),
    ]

    # 機体の bridge は、モータのフィードバックを /joint_states で出している（付け替えなし）
    models = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gamma_rviz.launch.py')),
        launch_arguments={'rviz': 'false', 'actual_topic': '/joint_states'}.items(),
    )
    # rviz 設定のトピック名（/plot/...、/status_text）は絶対名なので、この launch が名前空間つきで
    # include されても合うように、2 つのノードは名前空間をルートに固定する
    plot_node = Node(
        package='rabbits_gui',
        executable='motor_plot_node',
        name='motor_plot_node',
        namespace='/',
        output='screen',
        parameters=[gui_config],
        remappings=[('motor_joint_states', '/joint_states')],
    )
    text_node = Node(
        package='rabbits_gui',
        executable='status_text_node',
        name='status_text_node',
        namespace='/',
        output='screen',
        parameters=[gui_config],
    )

    # 床の上の位置を出すものが無いときは、bag の再生と同じフレームの並びを、原点に固定して出す
    def fixed_frame(parent, child):
        return Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='static_' + child,
            arguments=['--frame-id', parent, '--child-frame-id', child],
            condition=IfCondition(LaunchConfiguration('fixed_origin')),
        )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        on_exit=Shutdown(reason='rviz2 exited'),
    )

    return LaunchDescription(args + [
        models, plot_node, text_node,
        fixed_frame('odom', 'base_position'), fixed_frame('base_position', 'base_footprint'),
        rviz_node])
