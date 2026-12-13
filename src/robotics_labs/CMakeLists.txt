cmake_minimum_required(VERSION 3.8)
project(robotics_labs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# --- TP 1 : Noeud d'odométrie ---
add_executable(odometry_node src/odometry_node.cpp)
ament_target_dependencies(odometry_node
  rclcpp nav_msgs sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs
)
# --- TP 2 : Noeud de géoréférencement ---
add_executable(gps_georef_node src/gps_georef_node.cpp)
ament_target_dependencies(gps_georef_node
  rclcpp sensor_msgs nav_msgs
)
# --- TP 3 : Noeud réactif LiDAR ---
add_executable(lidar_reactive_node src/lidar_reactive_node.cpp)
ament_target_dependencies(lidar_reactive_node
  rclcpp sensor_msgs geometry_msgs
)
# --- TP 4 : Noeud d'évaluation de la fusion EKF ---
add_executable(fusion_evaluator_node src/fusion_evaluator_node.cpp)
ament_target_dependencies(fusion_evaluator_node
  rclcpp nav_msgs geometry_msgs
)
# --- TP 5 : Noeud de suivi du SLAM ---
add_executable(slam_monitor_node src/slam_monitoring.cpp)
ament_target_dependencies(slam_monitor_node
  rclcpp nav_msgs geometry_msgs tf2 tf2_ros
)
# Installation des exécutables
install(TARGETS
  odometry_node
  gps_georef_node
  lidar_reactive_node
  fusion_evaluator_node
  slam_monitor_node
  DESTINATION lib/${PROJECT_NAME}
)

# Installation des scripts Python (Mock Nodes)
install(PROGRAMS
  scripts/mock_sensor_node.py
  scripts/mock_maze_sim.py
  scripts/mock_fusion_sim.py
  scripts/mock_slam_sim.py
  DESTINATION lib/${PROJECT_NAME}
)

# Installation du dossier launch
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# Installation du dossier config (fichier ekf_config.yaml) -> share/robotics_labs/config/
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
# Installation du dossier maps (maze.png ) -> share/robotics_labs/maps/
install(DIRECTORY maps
  DESTINATION share/${PROJECT_NAME}
)
ament_package()