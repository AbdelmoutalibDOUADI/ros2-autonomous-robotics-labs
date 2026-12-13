#!/usr/bin/env python3

import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

try:
    from PIL import Image
    HAS_PIL = True
except ImportError:
    HAS_PIL = False


def quaternion_from_yaw(yaw: float):
    half = 0.5 * yaw
    return (0.0, 0.0, math.sin(half), math.cos(half))


class MockSlamSimulator(Node):
    def __init__(self):
        super().__init__('mock_slam_sim')

        # Paramètres configurables
        self.declare_parameter('map_image_path', '')
        self.declare_parameter('resolution', 0.025)          # 2.5 cm / pixel (400px = 10m)
        self.declare_parameter('robot_radius', 0.175)        # Rayon TurtleBot4 (en m)
        self.declare_parameter('enable_drift', True)         # Activer la dérive odométrique
        self.declare_parameter('linear_drift_factor', 1.02)  # +2% d'erreur sur distance roues
        self.declare_parameter('angular_drift_bias', 0.030)  # +0.030 rad/s en mouvement

        map_path = self.get_parameter('map_image_path').get_parameter_value().string_value
        self.res = self.get_parameter('resolution').get_parameter_value().double_value
        self.robot_radius = self.get_parameter('robot_radius').get_parameter_value().double_value
        self.enable_drift = self.get_parameter('enable_drift').get_parameter_value().bool_value
        self.lin_drift = self.get_parameter('linear_drift_factor').get_parameter_value().double_value
        self.ang_drift = self.get_parameter('angular_drift_bias').get_parameter_value().double_value

        # Chargement de la carte vérité terrain (strictement interne, non publiée sur /map)
        self.occ_grid = self._load_or_create_map(map_path)
        self.height_px, self.width_px = self.occ_grid.shape

        # Recherche d'un point de départ libre et centrage du repère odom (0, 0) dessus
        self.origin_col, self.origin_row = self._find_free_spawn()
        self.get_logger().info(
            f"Carte vérité terrain chargée ({self.width_px}x{self.height_px} px, res={self.res}m). "
            f"Spawn libre au pixel ({self.origin_col}, {self.origin_row})."
        )

        # État vérité terrain (dans le repère monde initialisé au spawn)
        self.x_true = 0.0
        self.y_true = 0.0
        self.theta_true = 0.0

        # État odométrique (entaché de dérive de glissement)
        self.x_odom = 0.0
        self.y_odom = 0.0
        self.theta_odom = 0.0

        # Commandes de vitesse courantes
        self.vx_cmd = 0.0
        self.wz_cmd = 0.0
        self.last_cmd_time = self.get_clock().now()

        # Publishers / Subscribers / TF
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self._cmd_callback, 10)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        self._publish_static_laser_tf()

        # Paramètres LiDAR (Type RPLIDAR A1M8 - 360°)
        self.num_rays = 360
        self.angle_min = -math.pi
        self.angle_max = math.pi
        self.angle_increment = (self.angle_max - self.angle_min) / self.num_rays
        self.range_min = 0.12
        self.range_max = 8.0
        self.ray_angles = np.linspace(
            self.angle_min, self.angle_max, self.num_rays, endpoint=False
        )
        self.ray_steps = np.arange(self.range_min, self.range_max, self.res * 0.8)

        # Timers : physique/odométrie à 30 Hz, LiDAR à 10 Hz
        self.dt = 1.0 / 30.0
        self.create_timer(self.dt, self._update_kinematics)
        self.create_timer(0.1, self._publish_scan)

    def _load_or_create_map(self, path: str) -> np.ndarray:
        """Retourne une grille booléenne (True = mur/obstacle, False = libre)."""
        if path and os.path.isfile(path) and HAS_PIL:
            img = Image.open(path).convert('L')
            arr = np.array(img)
            # Pixels sombres (< 128) = murs
            return arr < 128

        self.get_logger().warn(
            "Image maze.png introuvable ou PIL absent : génération d'un labyrinthe 2D par défaut."
        )
        grid = np.zeros((400, 400), dtype=bool)
        # Murs extérieurs
        grid[0:10, :] = True
        grid[-10:, :] = True
        grid[:, 0:10] = True
        grid[:, -10:] = True
        # Cloisons internes créant des couloirs et une boucle centrale
        grid[90:100, 10:280] = True
        grid[190:200, 120:390] = True
        grid[290:300, 10:260] = True
        grid[100:240, 180:190] = True
        return grid

    def _find_free_spawn(self):
        """Trouve la première cellule libre avec marge de sécurité pour le robot."""
        margin_px = int(math.ceil((self.robot_radius + 0.15) / self.res))
        for r in range(margin_px + 5, self.height_px - margin_px - 5, 4):
            for c in range(margin_px + 5, self.width_px - margin_px - 5, 4):
                patch = self.occ_grid[r - margin_px:r + margin_px + 1,
                                      c - margin_px:c + margin_px + 1]
                if not np.any(patch):
                    return c, r
        return self.width_px // 2, self.height_px // 2

    def _world_to_pixel(self, x: float, y: float):
        col = int(round(self.origin_col + x / self.res))
        row = int(round(self.origin_row - y / self.res))
        return col, row

    def _is_collision(self, x: float, y: float) -> bool:
        col, row = self._world_to_pixel(x, y)
        r_px = int(math.ceil(self.robot_radius / self.res))
        if (col - r_px < 0 or col + r_px >= self.width_px or
                row - r_px < 0 or row + r_px >= self.height_px):
            return True
        patch = self.occ_grid[row - r_px:row + r_px + 1, col - r_px:col + r_px + 1]
        return bool(np.any(patch))

    def _publish_static_laser_tf(self):
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_link'
        t.child_frame_id = 'base_scan'
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.1
        t.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(t)

    def _cmd_callback(self, msg: Twist):
        self.vx_cmd = max(-0.5, min(0.5, msg.linear.x))
        self.wz_cmd = max(-1.5, min(1.5, msg.angular.z))
        self.last_cmd_time = self.get_clock().now()

    def _update_kinematics(self):
        now = self.get_clock().now()
        # Sécurité deadman switch (0.5 s)
        if (now - self.last_cmd_time).nanoseconds * 1e-9 > 0.5:
            vx = 0.0
            wz = 0.0
        else:
            vx = self.vx_cmd
            wz = self.wz_cmd

        # 1. Mise à jour vérité terrain avec gestion des collisions contre les murs
        nx = self.x_true + vx * math.cos(self.theta_true) * self.dt
        ny = self.y_true + vx * math.sin(self.theta_true) * self.dt
        if not self._is_collision(nx, ny):
            self.x_true = nx
            self.y_true = ny
        else:
            # Glissement le long d'un seul axe si possible
            if not self._is_collision(nx, self.y_true):
                self.x_true = nx
            elif not self._is_collision(self.x_true, ny):
                self.y_true = ny
            else:
                vx = 0.0  # Bloqué contre le mur

        self.theta_true = math.atan2(
            math.sin(self.theta_true + wz * self.dt),
            math.cos(self.theta_true + wz * self.dt)
        )

        # 2. Mise à jour de l'odométrie (avec dérive systématique + bruit quand le robot bouge)
        is_moving = (abs(vx) > 1e-3 or abs(wz) > 1e-3)
        if self.enable_drift and is_moving:
            vx_odom = vx * self.lin_drift + np.random.normal(0.0, 0.005)
            wz_odom = wz + self.ang_drift * (1.0 if vx >= 0 else -1.0) + np.random.normal(0.0, 0.01)
        else:
            vx_odom = vx
            wz_odom = wz

        self.theta_odom = math.atan2(
            math.sin(self.theta_odom + wz_odom * self.dt),
            math.cos(self.theta_odom + wz_odom * self.dt)
        )
        self.x_odom += vx_odom * math.cos(self.theta_odom) * self.dt
        self.y_odom += vx_odom * math.sin(self.theta_odom) * self.dt

        qx, qy, qz, qw = quaternion_from_yaw(self.theta_odom)
        stamp = now.to_msg()

        # Publication TF : odom -> base_link
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_link'
        tf_msg.transform.translation.x = self.x_odom
        tf_msg.transform.translation.y = self.y_odom
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.x = qx
        tf_msg.transform.rotation.y = qy
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_msg)

        # Publication Topic /odom
        odom_msg = Odometry()
        odom_msg.header.stamp = stamp
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_link'
        odom_msg.pose.pose.position.x = self.x_odom
        odom_msg.pose.pose.position.y = self.y_odom
        odom_msg.pose.pose.orientation.x = qx
        odom_msg.pose.pose.orientation.y = qy
        odom_msg.pose.pose.orientation.z = qz
        odom_msg.pose.pose.orientation.w = qw
        odom_msg.twist.twist.linear.x = vx_odom
        odom_msg.twist.twist.angular.z = wz_odom
        self.odom_pub.publish(odom_msg)

    def _publish_scan(self):
        """Raycasting vectorisé NumPy depuis la pose vérité terrain."""
        global_angles = self.theta_true + self.ray_angles  # (360,)
        cos_a = np.cos(global_angles)[:, None]             # (360, 1)
        sin_a = np.sin(global_angles)[:, None]             # (360, 1)
        steps = self.ray_steps[None, :]                    # (1, S)

        wx = self.x_true + cos_a * steps
        wy = self.y_true + sin_a * steps

        cols = np.rint(self.origin_col + wx / self.res).astype(np.int32)
        rows = np.rint(self.origin_row - wy / self.res).astype(np.int32)

        out_of_bounds = (
            (cols < 0) | (cols >= self.width_px) |
            (rows < 0) | (rows >= self.height_px)
        )
        safe_cols = np.clip(cols, 0, self.width_px - 1)
        safe_rows = np.clip(rows, 0, self.height_px - 1)

        hits = out_of_bounds | self.occ_grid[safe_rows, safe_cols]
        has_hit = np.any(hits, axis=1)
        first_hit_idx = np.argmax(hits, axis=1)

        ranges = np.full(self.num_rays, float('inf'), dtype=np.float32)
        noise = np.random.normal(0.0, 0.01, size=self.num_rays).astype(np.float32)
        hit_distances = self.ray_steps[first_hit_idx].astype(np.float32) + noise
        ranges[has_hit] = np.clip(hit_distances[has_hit], self.range_min, self.range_max)

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'base_scan'
        scan.angle_min = float(self.angle_min)
        scan.angle_max = float(self.angle_max)
        scan.angle_increment = float(self.angle_increment)
        scan.time_increment = float(0.1 / self.num_rays)
        scan.scan_time = 0.1
        scan.range_min = float(self.range_min)
        scan.range_max = float(self.range_max)
        scan.ranges = ranges.tolist()
        self.scan_pub.publish(scan)


def main(args=None):
    rclpy.init(args=args)
    node = MockSlamSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
