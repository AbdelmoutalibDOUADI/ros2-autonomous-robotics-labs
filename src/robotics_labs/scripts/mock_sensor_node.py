#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, NavSatFix, NavSatStatus

class MockSensorNode(Node):
    def __init__(self):
        super().__init__('mock_sensor_node')
        
        # Publishers pour le TP1 (/joint_states) et le TP2 (/gps/fix)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.gps_pub = self.create_publisher(NavSatFix, '/gps/fix', 10)

        # Fréquence d'émission : 20 Hz
        self.timer = self.create_timer(0.05, self.timer_callback)

        self.t = 0.0
        # Coordonnées géodésiques de départ (Paris)
        self.ref_lat = 48.8584
        self.ref_lon = 2.2945
        self.ref_alt = 35.0

    def timer_callback(self):
        now = self.get_clock().now().to_msg()
        self.t += 0.05

        # -------------------------------------------------------------
        # 1. TP1 : Simulation des vitesses de roues (Trajectoire circulaire)
        # -------------------------------------------------------------
        js = JointState()
        js.header.stamp = now
        js.name = ['wheel_left_joint', 'wheel_right_joint']
        js.position = [0.0, 0.0]
        # Vitesses angulaires des roues (rad/s) : droite tourne plus vite que gauche
        js.velocity = [8.0, 12.0]
        js.effort = []
        self.joint_pub.publish(js)

        # -------------------------------------------------------------
        # 2. TP2 : Simulation d'un signal GPS en mouvement
        # -------------------------------------------------------------
        gps = NavSatFix()
        gps.header.stamp = now
        gps.header.frame_id = 'gps_link'
        gps.status.status = NavSatStatus.STATUS_FIX
        gps.status.service = NavSatStatus.SERVICE_GPS

        # Variation circulaire (~10 mètres d'amplitude)
        delta_lat = (10.0 / 111111.0) * math.cos(self.t * 0.1)
        delta_lon = (10.0 / (111111.0 * math.cos(math.radians(self.ref_lat)))) * math.sin(self.t * 0.1)

        gps.latitude = self.ref_lat + delta_lat
        gps.longitude = self.ref_lon + delta_lon
        gps.altitude = self.ref_alt + 0.5 * math.sin(self.t * 0.2)

        self.gps_pub.publish(gps)

def main(args=None):
    rclpy.init(args=args)
    node = MockSensorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()