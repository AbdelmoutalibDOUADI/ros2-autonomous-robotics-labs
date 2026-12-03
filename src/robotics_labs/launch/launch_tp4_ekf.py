import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('robotics_labs')
    ekf_config_path = os.path.join(pkg_dir, 'config', 'ekf_config.yaml')
    
    tb4_description_dir = get_package_share_directory('turtlebot4_description')
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb4_description_dir, 'launch', 'robot_description.launch.py')
        ),
        launch_arguments={'model': 'standard'}.items()
    )

    # 1. Simulateur multicapteurs (Odom + IMU + GPS)
    mock_sim_node = Node(
        package='robotics_labs',
        executable='mock_fusion_sim.py',
        name='mock_fusion_sim_node',
        output='screen'
    )

    # 2. Filtre de Kalman Etendu (package standard robot_localization)
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_config_path]
    )

    # 3. Noeud C++ d'evaluation et de trace de trajectoire
    evaluator_node = Node(
        package='robotics_labs',
        executable='fusion_evaluator_node',
        name='fusion_evaluator_node',
        output='screen'
    )

    # 4. Visualisation RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen'
    )

    return LaunchDescription([
        robot_description_launch,
        mock_sim_node,
        ekf_node,
        evaluator_node,
        rviz_node
    ])
