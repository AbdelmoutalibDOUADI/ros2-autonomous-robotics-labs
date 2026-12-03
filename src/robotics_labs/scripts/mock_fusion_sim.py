#!/usr/bin/env python3
import math
import random
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu
from geometry_msgs.msg import PoseStamped, TransformStamped
from tf2_ros import TransformBroadcaster


class MockFusionSimNode(Node):
    def __init__(self):
        super().__init__('mock_fusion_sim_node')

        # Paramètre dynamique pour simuler une perte de signal GPS
        self.declare_parameter('gps_blackout', False)

        # Publishers des capteurs simulés et de la vérité terrain
        self.gt_pub = self.create_publisher(Odometry, '/ground_truth/odom', 10)
        self.wheel_pub = self.create_publisher(Odometry, '/odom/wheel', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.gps_pub = self.create_publisher(Odometry, '/gps/odom', 10)

        # Publishers de chemins pour visualisation directe dans RViz2
        self.gt_path_pub = self.create_publisher(Path, '/path/ground_truth', 10)
        self.wheel_path_pub = self.create_publisher(Path, '/path/wheel_odom', 10)

        self.tf_broadcaster = TransformBroadcaster(self)

        # État réel du robot (Vérité terrain)
        self.true_x = 0.0
        self.true_y = 0.0
        self.true_theta = 0.0

        # État estimé par l'odométrie pure des roues (avec dérive)
        self.wheel_x = 0.0
        self.wheel_y = 0.0
        self.wheel_theta = 0.0

        self.gt_path = Path()
        self.gt_path.header.frame_id = 'odom'
        self.wheel_path = Path()
        self.wheel_path.header.frame_id = 'odom'

        self.sim_time = 0.0
        self.dt = 0.02  # 50 Hz (fréquence de base IMU)
        self.step_count = 0

        self.timer = self.create_timer(self.dt, self.update_loop)
        self.get_logger().info('Simulateur Multicapteurs (Odom + IMU + GPS) demarre.')

    def compute_trajectory_velocities(self, t):
        """Génère une commande de vitesse cyclique (circuit rectangulaire)."""
        cycle = t % 28.0
        if cycle < 10.0:
            return 0.8, 0.0        # Ligne droite 1 (8m)
        elif cycle < 14.0:
            return 0.2, math.pi / 8.0  # Virage 90 deg
        elif cycle < 20.0:
            return 0.8, 0.0        # Ligne droite 2 (4.8m)
        elif cycle < 24.0:
            return 0.2, math.pi / 8.0  # Virage 90 deg
        else:
            return 0.5, 0.0

    def yaw_to_quaternion(self, yaw):
        return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))

    def update_loop(self):
        now = self.get_clock().now().to_msg()
        v_true, w_true = self.compute_trajectory_velocities(self.sim_time)

        # 1. Mise à jour de la vérité terrain
        self.true_x += v_true * math.cos(self.true_theta) * self.dt
        self.true_y += v_true * math.sin(self.true_theta) * self.dt
        self.true_theta += w_true * self.dt

        # 2. Mise à jour de l'odométrie roues (glissement roue droite => biais angulaire + échelle)
        v_wheel = v_true * 0.96 + random.gauss(0.0, 0.02)
        w_wheel = w_true + 0.035 + random.gauss(0.0, 0.015)  # Dérive constante de ~2 deg/s
        self.wheel_x += v_wheel * math.cos(self.wheel_theta) * self.dt
        self.wheel_y += v_wheel * math.sin(self.wheel_theta) * self.dt
        self.wheel_theta += w_wheel * self.dt

        # 3. Publication IMU à 50 Hz (orientation précise + bruit léger)
        imu_msg = Imu()
        imu_msg.header.stamp = now
        imu_msg.header.frame_id = 'base_link'
        yaw_imu = self.true_theta + random.gauss(0.0, 0.015)
        qx, qy, qz, qw = self.yaw_to_quaternion(yaw_imu)
        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw
        imu_msg.orientation_covariance[8] = 0.0005  # Variance yaw
        imu_msg.angular_velocity.z = w_true + random.gauss(0.0, 0.01)
        imu_msg.angular_velocity_covariance[8] = 0.0002
        self.imu_pub.publish(imu_msg)

        # 4. Publication Odométrie roues et Vérité Terrain à 25 Hz
        if self.step_count % 2 == 0:
            self.publish_odometry(now, v_true, w_true, v_wheel, w_wheel)

        # 5. Publication GPS local ENU à 2 Hz (tous les 25 pas)
        if self.step_count % 25 == 0:
            blackout = self.get_parameter('gps_blackout').get_parameter_value().bool_value
            if not blackout:
                self.publish_gps(now)

        self.sim_time += self.dt
        self.step_count += 1

    def publish_odometry(self, stamp, v_true, w_true, v_wheel, w_wheel):
        # Vérité terrain
        gt_msg = Odometry()
        gt_msg.header.stamp = stamp
        gt_msg.header.frame_id = 'odom'
        gt_msg.child_frame_id = 'base_link'
        gt_msg.pose.pose.position.x = self.true_x
        gt_msg.pose.pose.position.y = self.true_y
        _, _, qz, qw = self.yaw_to_quaternion(self.true_theta)
        gt_msg.pose.pose.orientation.z = qz
        gt_msg.pose.pose.orientation.w = qw
        self.gt_pub.publish(gt_msg)

        # Odométrie roues bruitée
        wheel_msg = Odometry()
        wheel_msg.header.stamp = stamp
        wheel_msg.header.frame_id = 'odom'
        wheel_msg.child_frame_id = 'base_link'
        wheel_msg.pose.pose.position.x = self.wheel_x
        wheel_msg.pose.pose.position.y = self.wheel_y
        _, _, w_qz, w_qw = self.yaw_to_quaternion(self.wheel_theta)
        wheel_msg.pose.pose.orientation.z = w_qz
        wheel_msg.pose.pose.orientation.w = w_qw
        wheel_msg.twist.twist.linear.x = v_wheel
        wheel_msg.twist.twist.angular.z = w_wheel
        wheel_msg.twist.covariance[0] = 0.01   # Variance vx
        wheel_msg.twist.covariance[35] = 0.02  # Variance wz
        self.wheel_pub.publish(wheel_msg)

        # TF de la vérité terrain pour visualiser le robot réel dans RViz2
        tf_gt = TransformStamped()
        tf_gt.header.stamp = stamp
        tf_gt.header.frame_id = 'odom'
        tf_gt.child_frame_id = 'base_link_gt'
        tf_gt.transform.translation.x = self.true_x
        tf_gt.transform.translation.y = self.true_y
        tf_gt.transform.rotation.z = qz
        tf_gt.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf_gt)

        # Mise à jour des Path RViz2 (toutes les 0.2s)
        if self.step_count % 10 == 0:
            p_gt = PoseStamped()
            p_gt.header = gt_msg.header
            p_gt.pose = gt_msg.pose.pose
            self.gt_path.header.stamp = stamp
            self.gt_path.poses.append(p_gt)
            if len(self.gt_path.poses) > 600:
                self.gt_path.poses.pop(0)
            self.gt_path_pub.publish(self.gt_path)

            p_wh = PoseStamped()
            p_wh.header = wheel_msg.header
            p_wh.pose = wheel_msg.pose.pose
            self.wheel_path.header.stamp = stamp
            self.wheel_path.poses.append(p_wh)
            if len(self.wheel_path.poses) > 600:
                self.wheel_path.poses.pop(0)
            self.wheel_path_pub.publish(self.wheel_path)

    def publish_gps(self, stamp):
        gps_msg = Odometry()
        gps_msg.header.stamp = stamp
        gps_msg.header.frame_id = 'odom'
        gps_msg.child_frame_id = 'base_link'
        # Bruit gaussien important (sigma = 0.4m) typique d'un GPS standard
        gps_msg.pose.pose.position.x = self.true_x + random.gauss(0.0, 0.4)
        gps_msg.pose.pose.position.y = self.true_y + random.gauss(0.0, 0.4)
        gps_msg.pose.pose.orientation.w = 1.0
        # Matrice de covariance R (sigma^2 = 0.16)
        gps_msg.pose.covariance[0] = 0.16
        gps_msg.pose.covariance[7] = 0.16
        self.gps_pub.publish(gps_msg)


def main(args=None):
    rclpy.init(args=args)
    node = MockFusionSimNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()