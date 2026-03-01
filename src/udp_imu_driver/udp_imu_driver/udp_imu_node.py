#!/usr/bin/env python3

import socket
import json
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix, NavSatStatus
from builtin_interfaces.msg import Time


class UdpImuNode(Node):
    def __init__(self):
        super().__init__('udp_imu_node')

        # Parameters
        self.declare_parameter('port', 9000)
        self.declare_parameter('frame_id', 'imu_link')

        self.port = self.get_parameter('port').value
        self.frame_id = self.get_parameter('frame_id').value

        # Publisher
        self.imu_pub = self.create_publisher(Imu, '/imu/data', 10)
        self.gps_pub = self.create_publisher(NavSatFix, '/gps/fix', 10)

        # UDP Socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(('0.0.0.0', self.port))

        self.get_logger().info(f'Listening for UDP IMU data on port {self.port}')

        # Run UDP listener in separate thread
        self.thread = threading.Thread(target=self.listen_loop, daemon=True)
        self.thread.start()

    def listen_loop(self):
        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(4096)
                self.handle_packet(data)
            except Exception as e:
                self.get_logger().error(f'UDP error: {e}')

    def publish_gps_msg(self, lat, lon, alt, now):
        gps_msg = NavSatFix()

        gps_msg.header.stamp = now
        gps_msg.header.frame_id = "gps_link"

        gps_msg.latitude = lat
        gps_msg.longitude = lon
        gps_msg.altitude = alt

        gps_msg.status.status = NavSatStatus.STATUS_FIX
        gps_msg.status.service = NavSatStatus.SERVICE_GPS

        gps_msg.position_covariance[0] = 4.0 #var(lat)
        gps_msg.position_covariance[4] = 4.0 #var(lon)
        gps_msg.position_covariance[8] = 8.0 #var((alt)

        gps_msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN

        self.gps_pub.publish(gps_msg)

    def publish_imu_msg(self, qx, qy, qz, qw, ax, ay, az, gx, gy, gz, now):
        imu_msg = Imu()

        imu_msg.header.stamp = now
        imu_msg.header.frame_id = self.frame_id

        imu_msg.orientation.x = qx
        imu_msg.orientation.y = qy
        imu_msg.orientation.z = qz
        imu_msg.orientation.w = qw
        
        imu_msg.angular_velocity.x = gx
        imu_msg.angular_velocity.y = gy
        imu_msg.angular_velocity.z = gz
        
        imu_msg.linear_acceleration.x = ax * 9.81
        imu_msg.linear_acceleration.y = ay * 9.81
        imu_msg.linear_acceleration.z = az * 9.81
        
        imu_msg.orientation_covariance[0] = -1
        
        self.imu_pub.publish(imu_msg)

    def handle_packet(self, data):
        try:
            decoded = data.decode('utf-8').strip()
            parts = decoded.split(',')

            msg_type = parts[0]
            now = self.get_clock().now().to_msg()

            if msg_type == "GPS":
                lat, lon, alt= map(float, parts[1:])   
                self.publish_gps_msg(lat, lon, alt, now)
            elif msg_type == "IMU":
                qx, qy, qz, qw, ax, ay, az, gx, gy, gz = map(float, parts[1:])

                self.publish_imu_msg(qx, qy, qz, qw, ax, ay, az, gz, gy, gz, now)

        except Exception as e:
            print("erorr:", e)

def main(args=None):
    rclpy.init(args=args)
    node = UdpImuNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

