import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Chargement du skin TurtleBot4
    tb4_description_dir = get_package_share_directory('turtlebot4_description')
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb4_description_dir, 'launch', 'robot_description.launch.py')
        ),
        launch_arguments={'model': 'standard'}.items()  # 'standard' ou 'lite'
    )

    # Générateur de fausses données capteurs
    mock_node = Node(
        package='robotics_labs',
        executable='mock_sensor_node.py',
        name='mock_sensor_node',
        output='screen'
    )

    # TODO (Exercice 4) : Noeud d'odométrie
    odom_node = Node(
        package='robotics_labs',
        executable='odometry_node',
        name='odometry_node',
        output='screen'
    )
    # TP2 : Noeud de géoréférencement
    gps_node = Node(
        package='robotics_labs',
        executable='gps_georef_node',
        name='gps_georef_node',
        output='screen'
    )
    # Visualisation RViz2
    rviz_config = os.path.join(
        get_package_share_directory('robotics_labs'), 'config', 'config.rviz')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config]
    )

    return LaunchDescription([
        mock_node,
        # TODO (Exercice 4) : ajouter noeud d'odométrie,
        rviz_node,
        odom_node,
        robot_description_launch,
        gps_node
    ])