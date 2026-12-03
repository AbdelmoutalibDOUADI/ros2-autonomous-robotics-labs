import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    tb4_description_dir = get_package_share_directory('turtlebot4_description')
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb4_description_dir, 'launch', 'robot_description.launch.py')
        ),
        launch_arguments={'model': 'standard'}.items()
    )
    
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='static_tf_map_odom',
        arguments=['0','0','0','0','0','0','map','odom']
    )

    mock_maze_node = Node(
        package='robotics_labs',
        executable='mock_maze_sim.py',
        name='mock_maze_sim_node',
        output='screen'
    )

    # Ajouter votre noeud réactif
    reactive_node = Node(
        package='robotics_labs',
        executable='lidar_reactive_node',
        name='reactive_node',
        output='screen'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen'
    )

    return LaunchDescription([
        robot_description_launch,
        static_tf,
        mock_maze_node,
        reactive_node,
        rviz_node
    ])
