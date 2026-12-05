"""
gamma の bag の再生を rviz で見る: Command / Actual の 2 体 + グラフ + テキスト + 入力 / 再生パネル.

前提: rosbag2 のプレーヤー（ros2 bag play --clock --loop、joint_states → motor_joint_states に
リマップ）が外で動いている（rabbits_bringup の gamma_replay.launch.py）。プレーヤーはここでは起動しない。

  gamma_rviz.launch.py（rviz:=false）: ミキサー × 2、robot_state_publisher × 2、imu_footprint_node
  motor_plot_node: モータごとの effort → plot/<短い名前>/effort（rviz の Plotter2D が描く）
  status_text_node: モード・HP・熱量 → status_text（rviz の文字表示が描く）
  rviz2: rviz/gamma_replay.rviz（グラフ、テキスト、入力パネル InputPanel、再生パネル PlaybackPanel）。
         索引のパスをパラメータ replay_index で渡す。グラフとテキストの表示は jsk_rviz_plugins が要る

全ノードを sim time で動かす。sim time でないと、巻き戻したときに robot_state_publisher が
関節の TF を出さなくなり、モデルが固まる。rviz2 を閉じたら launch 全体を終える。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    share = get_package_share_directory('rabbits_gui')
    default_rviz = os.path.join(share, 'rviz', 'gamma_replay.rviz')
    gui_config = os.path.join(share, 'config', 'gamma.yaml')

    args = [
        DeclareLaunchArgument(
            'replay_index', default_value='',
            description='再生用 bag の索引（replay_index.yaml）のパス。空だと再生パネルは無効になる'),
        DeclareLaunchArgument(
            'rviz_config', default_value=default_rviz, description='rviz2 の設定ファイル'),
    ]

    models = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'gamma_rviz.launch.py')),
        launch_arguments={'rviz': 'false'}.items(),
    )
    # グラフ（Plotter2D）用の値と、モード・HP・熱量のテキスト。
    # rviz 設定のトピック名（/plot/...、/status_text）は絶対名なので、この launch が名前空間つきで
    # include されても合うように、2 つのノードは名前空間をルートに固定する
    plot_node = Node(
        package='rabbits_gui',
        executable='motor_plot_node',
        name='motor_plot_node',
        namespace='/',
        output='screen',
        parameters=[gui_config],
    )
    text_node = Node(
        package='rabbits_gui',
        executable='status_text_node',
        name='status_text_node',
        namespace='/',
        output='screen',
        parameters=[gui_config],
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'replay_index': LaunchConfiguration('replay_index')}],
        on_exit=Shutdown(reason='rviz2 exited'),
    )

    # SetParameter は、同じ GroupAction の中であとに書いたノード全部（include した先も）に効く
    view = GroupAction(
        [SetParameter('use_sim_time', True), models, plot_node, text_node, rviz_node])

    return LaunchDescription(args + [view])
