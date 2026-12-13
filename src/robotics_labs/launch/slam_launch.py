import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('robotics_labs')
    slam_toolbox_dir = get_package_share_directory('slam_toolbox')

    map_image_path = os.path.join(pkg_dir, 'maps', 'maze.png')
    slam_params_path = os.path.join(pkg_dir, 'config', 'slam_params_solution.yaml')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='À activer uniquement avec Gazebo'
    )
    
    tb4_description_dir = get_package_share_directory('turtlebot4_description')
    robot_description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb4_description_dir, 'launch', 'robot_description.launch.py')
        ),
        launch_arguments={'model': 'standard'}.items()
    )


    # 1. Simulateur 2D LiDAR + Odométrie dérivante
    mock_slam_sim = Node(
        package='robotics_labs',
        executable='mock_slam_sim.py',
        name='mock_slam_sim',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'map_image_path': map_image_path,
            'resolution': 0.025,
            'enable_drift': True
        }]
    )

    # 2. Launch slam_toolbox
    slam_toolbox_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_dir, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': slam_params_path,
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }.items()
    )

    # 3. Noeud d'analyse de trajectoires et de grille d'occupation
    slam_monitor_node = Node(
        package='robotics_labs',
        executable='slam_monitor_node',
        name='slam_monitor_node',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    # 4. Visualisation RViz2
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': False}]
    )

    return LaunchDescription([
    	robot_description_launch,
        use_sim_time_arg,
        mock_slam_sim,
        slam_toolbox_launch,
        slam_monitor_node,
        rviz_node
    ])
