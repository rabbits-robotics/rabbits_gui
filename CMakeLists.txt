cmake_minimum_required(VERSION 3.8)
project(rabbits_gui)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rabbits_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(rabcl REQUIRED)
find_package(rabbits_description REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosbag2_interfaces REQUIRED)
find_package(rviz_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)

include_directories(include)

set(NODE_DEPS rclcpp sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs rabcl)

# Actual の胴体の置き方（base_footprint → actual/base_link）を IMU の傾きと脚の接地点から出す
add_executable(imu_footprint_node src/node/imu_footprint_node.cpp)
ament_target_dependencies(imu_footprint_node ${NODE_DEPS})
target_link_libraries(imu_footprint_node rabbits_description::rabbits_description)

# bag の再生のロジック（core/）。rclcpp にも Qt にも触れない
add_library(rabbits_gui_core STATIC
  src/core/bag_scanner.cpp
  src/core/input_history.cpp
  src/core/motor_plot.cpp
  src/core/odometry_integrator.cpp
  src/core/peak_hold.cpp
  src/core/playback_model.cpp
  src/core/replay_bake.cpp
  src/core/replay_index.cpp
  src/core/status_text.cpp
)
set_target_properties(rabbits_gui_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(rabbits_gui_core yaml-cpp::yaml-cpp)
ament_target_dependencies(rabbits_gui_core rosbag2_cpp rosbag2_storage rabcl)

# オドメトリをメッセージとやり取りする部品。焼き込みとリアルタイムのノードが、同じものを使う
add_library(rabbits_gui_odometry STATIC
  src/node/odometry_tf.cpp
)
set_target_properties(rabbits_gui_odometry PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(rabbits_gui_odometry rabbits_gui_core)
ament_target_dependencies(rabbits_gui_odometry rclcpp sensor_msgs geometry_msgs tf2_msgs)

# 焼き込みで足すもの（オドメトリ）。bag のメッセージを復号するので rclcpp に触れる。core とは別のライブラリにする
add_library(rabbits_gui_bake STATIC
  src/node/odometry_addon.cpp
)
set_target_properties(rabbits_gui_bake PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(rabbits_gui_bake rabbits_gui_odometry)
ament_target_dependencies(rabbits_gui_bake rclcpp sensor_msgs tf2_msgs)

# 床の上の位置と向き（odom → base_position → base_footprint）をリアルタイムに出す
add_executable(odometry_node src/node/odometry_node.cpp)
target_link_libraries(odometry_node rabbits_gui_odometry)
ament_target_dependencies(odometry_node rclcpp sensor_msgs tf2_ros)

# 元の bag から再生用 bag と索引を作る
add_executable(replay_bake src/node/replay_bake_node.cpp)
target_link_libraries(replay_bake rabbits_gui_bake)
ament_target_dependencies(replay_bake rclcpp)

# グラフ（rviz の Plotter2D）用に、モータごとの effort と温度を出す
add_executable(motor_plot_node src/node/motor_plot_node.cpp)
target_link_libraries(motor_plot_node rabbits_gui_core)
ament_target_dependencies(motor_plot_node rclcpp sensor_msgs std_msgs rabbits_msgs)

# 画面の隅に出すテキスト（モード、HP、熱量）を出す
add_executable(status_text_node src/node/status_text_node.cpp)
target_link_libraries(status_text_node rabbits_gui_core)
ament_target_dependencies(status_text_node rclcpp std_msgs rabbits_msgs)

# rosbag2 のプレーヤーをサービスで操作する（再生パネルが使う）
add_library(rabbits_gui_player STATIC
  src/node/player_client.cpp
)
set_target_properties(rabbits_gui_player PROPERTIES POSITION_INDEPENDENT_CODE ON)
ament_target_dependencies(rabbits_gui_player rclcpp rosbag2_interfaces)

# rviz のパネル（panel/）。Q_OBJECT を持つヘッダは、moc に掛けるためにソースと一緒に並べる
add_library(rabbits_gui_panels SHARED
  include/rabbits_gui/panel/input_panel.hpp
  include/rabbits_gui/panel/playback_panel.hpp
  include/rabbits_gui/panel/timeline_widget.hpp
  src/panel/dock_placement.cpp
  src/panel/input_panel.cpp
  src/panel/playback_panel.cpp
  src/panel/timeline_widget.cpp
)
set_target_properties(rabbits_gui_panels PROPERTIES AUTOMOC ON)
target_link_libraries(rabbits_gui_panels rabbits_gui_core rabbits_gui_player Qt5::Widgets)
ament_target_dependencies(rabbits_gui_panels rclcpp rviz_common pluginlib rabbits_msgs)
pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

install(TARGETS rabbits_gui_panels
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  imu_footprint_node
  motor_plot_node
  odometry_node
  replay_bake
  status_text_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config
  launch
  rviz
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)

  add_library(imu_footprint_node_lib STATIC src/node/imu_footprint_node.cpp)
  ament_target_dependencies(imu_footprint_node_lib ${NODE_DEPS})
  target_link_libraries(imu_footprint_node_lib rabbits_description::rabbits_description)
  target_compile_definitions(imu_footprint_node_lib PRIVATE RABBITS_GUI_EXCLUDE_MAIN)

  ament_add_gtest(test_imu_footprint_node test/test_imu_footprint_node.cpp)
  target_link_libraries(test_imu_footprint_node imu_footprint_node_lib)

  ament_add_gtest(test_bag_scanner test/test_bag_scanner.cpp)
  target_link_libraries(test_bag_scanner rabbits_gui_core)

  ament_add_gtest(test_replay_index test/test_replay_index.cpp)
  target_link_libraries(test_replay_index rabbits_gui_core)

  ament_add_gtest(test_replay_bake test/test_replay_bake.cpp)
  target_link_libraries(test_replay_bake rabbits_gui_core)
  ament_target_dependencies(test_replay_bake rosbag2_cpp rosbag2_storage)

  ament_add_gtest(test_playback_model test/test_playback_model.cpp)
  target_link_libraries(test_playback_model rabbits_gui_core)

  ament_add_gtest(test_player_client test/test_player_client.cpp)
  target_link_libraries(test_player_client rabbits_gui_player)
  ament_target_dependencies(test_player_client rclcpp rosbag2_interfaces)

  ament_add_gtest(test_motor_plot test/test_motor_plot.cpp)
  target_link_libraries(test_motor_plot rabbits_gui_core)

  add_library(motor_plot_node_lib STATIC src/node/motor_plot_node.cpp)
  target_link_libraries(motor_plot_node_lib rabbits_gui_core)
  ament_target_dependencies(motor_plot_node_lib rclcpp sensor_msgs std_msgs rabbits_msgs)
  target_compile_definitions(motor_plot_node_lib PRIVATE RABBITS_GUI_EXCLUDE_MAIN)

  ament_add_gtest(test_motor_plot_node test/test_motor_plot_node.cpp)
  target_link_libraries(test_motor_plot_node motor_plot_node_lib)

  ament_add_gtest(test_status_text test/test_status_text.cpp)
  target_link_libraries(test_status_text rabbits_gui_core)

  add_library(status_text_node_lib STATIC src/node/status_text_node.cpp)
  target_link_libraries(status_text_node_lib rabbits_gui_core)
  ament_target_dependencies(status_text_node_lib rclcpp std_msgs rabbits_msgs)
  target_compile_definitions(status_text_node_lib PRIVATE RABBITS_GUI_EXCLUDE_MAIN)

  ament_add_gtest(test_status_text_node test/test_status_text_node.cpp)
  target_link_libraries(test_status_text_node status_text_node_lib)

  ament_add_gtest(test_input_history test/test_input_history.cpp)
  target_link_libraries(test_input_history rabbits_gui_core)

  ament_add_gtest(test_peak_hold test/test_peak_hold.cpp)
  target_link_libraries(test_peak_hold rabbits_gui_core)

  ament_add_gtest(test_odometry_integrator test/test_odometry_integrator.cpp)
  target_link_libraries(test_odometry_integrator rabbits_gui_core)

  add_library(odometry_node_lib STATIC src/node/odometry_node.cpp)
  target_link_libraries(odometry_node_lib rabbits_gui_odometry)
  ament_target_dependencies(odometry_node_lib rclcpp sensor_msgs tf2_ros)
  target_compile_definitions(odometry_node_lib PRIVATE RABBITS_GUI_EXCLUDE_MAIN)

  ament_add_gtest(test_odometry_node test/test_odometry_node.cpp)
  target_link_libraries(test_odometry_node odometry_node_lib)
  ament_target_dependencies(test_odometry_node rclcpp sensor_msgs tf2_msgs)

  ament_add_gtest(test_odometry_addon test/test_odometry_addon.cpp)
  target_link_libraries(test_odometry_addon rabbits_gui_bake)
  ament_target_dependencies(test_odometry_addon rclcpp sensor_msgs std_msgs tf2_msgs rabcl rosbag2_cpp rosbag2_storage)
endif()

ament_package()
