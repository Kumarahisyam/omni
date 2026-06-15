#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
import math
import numpy as np

class FuzzySFMNode(Node):
    def __init__(self):
        super().__init__('fuzzy_sfm_node')
        
        # Penyesuaian QoS Profile untuk sinkronisasi aliran data LiDAR
        self.scan_sub = self.create_subscription(
            LaserScan, 
            '/scan', 
            self.scan_callback, 
            qos_profile_sensor_data
        )
        
        # Integrasi saluran Odometri terfilter dari EKF
        self.pose_sub = self.create_subscription(
            Odometry, 
            '/odometry/filtered', 
            self.pose_callback, 
            10
        )
        
        # Registrasi saluran penerimaan tujuan spasial secara dinamis
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.current_x = 0.0
        self.current_y = 0.0
        
        self.goal_x = 0.0
        self.goal_y = 0.0
        self.has_active_goal = False
        
        self.min_obstacle_distance = float('inf')
        self.repulsive_vector = [0.0, 0.0]

        self.get_logger().info('Algoritma Navigasi Fuzzy SFM beroperasi penuh dan berstatus siaga.')

    def goal_callback(self, msg: PoseStamped):
        """Memproses ekstraksi koordinat target dari terminal atau stasiun kendali"""
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y
        self.has_active_goal = True
        self.get_logger().info(f'Instruksi Spasial Diterima: Navigasi menuju X={self.goal_x:.2f}, Y={self.goal_y:.2f}')

    def pose_callback(self, msg: Odometry):
        """Menyerap estimasi orientasi dan posisi absolut robot dari EKF"""
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

    def scan_callback(self, msg: LaserScan):
        """Kalkulasi Vektor Tolak secara eksklusif memanfaatkan pemindaian LiDAR"""
        ranges = np.array(msg.ranges)
        valid_indices = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        valid_ranges = ranges[valid_indices]
        
        if len(valid_ranges) == 0:
            self.repulsive_vector = [0.0, 0.0]
            self.min_obstacle_distance = float('inf')
        else:
            self.min_obstacle_distance = np.min(valid_ranges)
            angles = msg.angle_min + np.where(valid_indices)[0] * msg.angle_increment
            
            force_magnitude = 1.0 / (valid_ranges ** 2)
            fx = np.sum(force_magnitude * np.cos(angles + math.pi))
            fy = np.sum(force_magnitude * np.sin(angles + math.pi))
            self.repulsive_vector = [fx, fy]
            
        self.calculate_kinematics()

    def calculate_kinematics(self):
        """Mekanisme kalkulasi resultan gaya dan translasi matriks kecepatan tiga roda"""
        if not self.has_active_goal:
            self.stop_robot()
            return

        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y
        distance_to_goal = math.hypot(dx, dy)
        
        if distance_to_goal < 0.1:
            self.get_logger().info('Toleransi spasial terpenuhi. Target navigasi berhasil dicapai.')
            self.has_active_goal = False
            self.stop_robot()
            return
            
        attractive_vector = [dx / distance_to_goal, dy / distance_to_goal]
        
        if self.min_obstacle_distance < 0.8:
            weight_repulsive = 1.5
            weight_attractive = 0.5
        else:
            weight_repulsive = 0.2
            weight_attractive = 1.0
            
        result_fx = (weight_attractive * attractive_vector[0]) + (weight_repulsive * self.repulsive_vector[0])
        result_fy = (weight_attractive * attractive_vector[1]) + (weight_repulsive * self.repulsive_vector[1])
        
        max_speed = 0.3
        magnitude = math.hypot(result_fx, result_fy)
        if magnitude > 0:
            vx = (result_fx / magnitude) * max_speed
            vy = (result_fy / magnitude) * max_speed
        else:
            vx, vy = 0.0, 0.0
            
        self.publish_velocity(vx, vy, 0.0)

    def stop_robot(self):
        self.publish_velocity(0.0, 0.0, 0.0)

    def publish_velocity(self, vx, vy, vz):
        cmd_msg = Twist()
        cmd_msg.linear.x = vx
        cmd_msg.linear.y = vy
        cmd_msg.angular.z = vz
        self.cmd_pub.publish(cmd_msg)

def main(args=None):
    rclpy.init(args=args)
    node = FuzzySFMNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
