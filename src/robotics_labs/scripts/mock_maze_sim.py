#!/usr/bin/env python3
import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Twist, TransformStamped
from tf2_ros import TransformBroadcaster

class MockMazeSimNode(Node):
    def __init__(self):
        super().__init__('mock_maze_sim_node')

        # Publishers et Subscribers
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 10)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_callback, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Génération de la grille de labyrinthe (100x100 cellules, 5m x 5m)
        self.resolution = 0.05  # 5cm par cellule
        self.width = 100
        self.height = 100
        self.grid = self.create_default_maze()

        # Pose initiale du robot (x, y, theta)
        self.robot_x = 0.5  # mètres
        self.robot_y = 0.5  # mètres
        self.robot_theta = 0.0  # radians

        self.linear_vel = 0.0
        self.angular_vel = 0.0

        # Timers : Mise à jour physique (20Hz) et publication de la carte (1Hz)
        self.dt = 0.05
        self.timer = self.create_timer(self.dt, self.update_simulation)
        self.map_timer = self.create_timer(1.0, self.publish_map)

        self.get_logger().info("Simulateur 2D Labyrinthe demarre avec succes !")

    def create_default_maze(self):
        """ Crée la structure matricielle du labyrinthe (0=Libre, 100=Obstacle) """
        grid = np.zeros((self.height, self.width), dtype=np.int8)
        
        # Murs périphériques
        grid[0, :] = 100
        grid[-1, :] = 100
        grid[:, 0] = 100
        grid[:, -1] = 100

        # Murs intérieurs du labyrinthe
        grid[20:80, 20] = 100
        grid[20, 20:60] = 100
        grid[40:80, 40] = 100
        grid[60, 40:80] = 100
        grid[20:60, 80] = 100

        return grid

    def cmd_callback(self, msg: Twist):
        self.linear_vel = msg.linear.x
        self.angular_vel = msg.angular.z

    def update_simulation(self):
        # Intégration cinématique (Euler)
        new_x = self.robot_x + self.linear_vel * math.cos(self.robot_theta) * self.dt
        new_y = self.robot_y + self.linear_vel * math.sin(self.robot_theta) * self.dt
        new_theta = self.robot_theta + self.angular_vel * self.dt

        # Test de collision basique
        cell_x = int(new_x / self.resolution)
        cell_y = int(new_y / self.resolution)

        if 0 <= cell_x < self.width and 0 <= cell_y < self.height:
            if self.grid[cell_y, cell_x] < 50: # Pas d'obstacle
                self.robot_x = new_x
                self.robot_y = new_y

        self.robot_theta = new_theta

        # Diffusion des transformations TF et du scan LiDAR
        now = self.get_clock().now().to_msg()
        self.broadcast_tf(now)
        self.publish_scan(now)

    def broadcast_tf(self, timestamp):
        # odom -> base_link
        t = TransformStamped()
        t.header.stamp = timestamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.robot_x
        t.transform.translation.y = self.robot_y
        t.transform.translation.z = 0.0
        
        # Quaternion d'orientation yaw (z)
        t.transform.rotation.z = math.sin(self.robot_theta / 2.0)
        t.transform.rotation.w = math.cos(self.robot_theta / 2.0)

        # base_link -> lidar_link
        t_lidar = TransformStamped()
        t_lidar.header.stamp = timestamp
        t_lidar.header.frame_id = 'base_link'
        t_lidar.child_frame_id = 'lidar_link'
        t_lidar.transform.rotation.w = 1.0

        self.tf_broadcaster.sendTransform([t, t_lidar])

    def publish_scan(self, timestamp):
        scan = LaserScan()
        scan.header.stamp = timestamp
        scan.header.frame_id = 'lidar_link'
        
        scan.angle_min = -math.pi / 2   # -90 deg
        scan.angle_max = math.pi / 2    # +90 deg
        scan.angle_increment = math.pi / 180.0 # 1 deg
        scan.range_min = 0.1
        scan.range_max = 8.0

        num_rays = int((scan.angle_max - scan.angle_min) / scan.angle_increment) + 1
        ranges = []

        # Raycasting 2D sur la grille
        for i in range(num_rays):
            ray_angle = self.robot_theta + scan.angle_min + i * scan.angle_increment
            dist = self.cast_ray(ray_angle, scan.range_min, scan.range_max)
            ranges.append(dist)

        scan.ranges = ranges
        self.scan_pub.publish(scan)

    def cast_ray(self, angle, r_min, r_max):
        step = 0.02 # Pas de recherche de 2cm
        r = r_min
        cos_a = math.cos(angle)
        sin_a = math.sin(angle)

        while r < r_max:
            x_check = self.robot_x + r * cos_a
            y_check = self.robot_y + r * sin_a

            cell_x = int(x_check / self.resolution)
            cell_y = int(y_check / self.resolution)

            if cell_x < 0 or cell_x >= self.width or cell_y < 0 or cell_y >= self.height:
                return r # Limite de la carte atteinte
            if self.grid[cell_y, cell_x] >= 50:
                return r # Collision mur

            r += step

        return float('inf')

    def publish_map(self):
        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = self.get_clock().now().to_msg()
        grid_msg.header.frame_id = 'odom'
        
        grid_msg.info.resolution = self.resolution
        grid_msg.info.width = self.width
        grid_msg.info.height = self.height
        grid_msg.info.origin.position.x = 0.0
        grid_msg.info.origin.position.y = 0.0
        grid_msg.info.origin.orientation.w = 1.0

        grid_msg.data = self.grid.flatten().tolist()
        self.map_pub.publish(grid_msg)

def main(args=None):
    rclpy.init(args=args)
    node = MockMazeSimNode()
    rclpy.spin(node)
    node.destroy_node()

if __name__ == '__main__':
    main()
