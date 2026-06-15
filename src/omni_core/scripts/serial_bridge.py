#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import serial
import sys
import math

class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')
        
        # PORT DISESUAIKAN DENGAN ARDUINO IDE ANDA
        self.declare_parameter('port', '/dev/ttyUSB0')
        self.declare_parameter('baudrate', 115200)
        
        port = self.get_parameter('port').get_parameter_value().string_value
        baudrate = self.get_parameter('baudrate').get_parameter_value().integer_value
        
        try:
            self.ser = serial.Serial(port, baudrate, timeout=0.1)
            self.get_logger().info(f'Berhasil terhubung ke ESP32 melalui {port}')
        except serial.SerialException as e:
            self.get_logger().error(f'Gagal membuka port serial: {str(e)}')
            sys.exit(1)
            
        self.odom_pub = self.create_publisher(Odometry, '/odom/unfiltered', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.cmd_vel_sub = self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        self.timer = self.create_timer(0.02, self.read_serial_data)

    def cmd_vel_callback(self, msg: Twist):
        if self.ser.is_open:
            packet = f"{msg.linear.x:.3f},{msg.linear.y:.3f},{msg.angular.z:.3f}\n"
            self.ser.write(packet.encode('utf-8'))

    def read_serial_data(self):
        if self.ser.is_open and self.ser.in_waiting > 0:
            try:
                line = self.ser.readline().decode('utf-8').strip()
                if line.startswith('$ODOM,'):
                    data = line.split(',')
                    # WAJIB 8 KARENA DATA DARI ESP32 SEKARANG ADA 8
                    if len(data) == 8:
                        local_vx = float(data[4])
                        local_vy = float(data[5])
                        local_w = float(data[6])
                        gyro_z = float(data[7]) 
                        
                        current_time = self.get_clock().now().to_msg()
                        
                        odom_msg = Odometry()
                        odom_msg.header.stamp = current_time
                        odom_msg.header.frame_id = 'odom'
                        odom_msg.child_frame_id = 'base_link'
                        
                        odom_msg.twist.twist.linear.x = local_vx
                        odom_msg.twist.twist.linear.y = local_vy
                        odom_msg.twist.twist.angular.z = local_w
                        
                        odom_msg.twist.covariance[0] = 0.01   
                        odom_msg.twist.covariance[7] = 0.01   
                        odom_msg.twist.covariance[35] = 10.0  
                        
                        self.odom_pub.publish(odom_msg)
                        
                        imu_msg = Imu()
                        imu_msg.header.stamp = current_time
                        imu_msg.header.frame_id = 'imu_link'
                        
                        # MENGGUNAKAN DATA GYRO MURNI
                        imu_msg.angular_velocity.z = gyro_z 
                        
                        imu_msg.angular_velocity_covariance[8] = 0.001 
                        imu_msg.orientation_covariance[0] = -1.0
                        
                        self.imu_pub.publish(imu_msg)
                        
            except Exception as e:
                self.get_logger().warn(f'Gagal memproses baris data serial: {str(e)}')

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
