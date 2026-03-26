#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import pandas as pd
import os
from datetime import datetime

class OdomExcelLogger(Node):
    def __init__(self):
        super().__init__('odom_excel_logger')
        
        # Parameters
        self.declare_parameter('output_dir', './logs')
        self.declare_parameter('file_prefix', 'odom_log')
        
        output_dir = self.get_parameter('output_dir').get_parameter_value().string_value
        file_prefix = self.get_parameter('file_prefix').get_parameter_value().string_value
        
        if not os.path.exists(output_dir):
            os.makedirs(output_dir)
            
        timestamp = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.output_file = os.path.join(output_dir, f"{file_prefix}_{timestamp}.csv")
        self.get_logger().info(f"Logging odometry to: {self.output_file}")
        
        # Subscribe to odomimu (default topic in OpenVINS)
        self.subscription = self.create_subscription(
            Odometry,
            '/ov_msckf/odomimu',
            self.odom_callback,
            10)
        
        self.data_buffer = []
        self.save_interval = 100 # Save every 100 messages to prevent too many disk writes
        self.count = 0
        
        # Define header
        self.header = [
            'timestamp', 
            'p_x', 'p_y', 'p_z', 
            'q_x', 'q_y', 'q_z', 'q_w',
            'v_lin_x', 'v_lin_y', 'v_lin_z',
            'v_ang_x', 'v_ang_y', 'v_ang_z'
        ]
        # Add 36 covariance entries (6x6 matrix)
        for i in range(36):
            self.header.append(f'cov_{i}')
            
        # Write header
        with open(self.output_file, 'w') as f:
            f.write(','.join(self.header) + '\n')

    def odom_callback(self, msg):
        # Extract data
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v_lin = msg.twist.twist.linear
        v_ang = msg.twist.twist.angular
        cov = msg.pose.covariance # flat array of 36
        
        row = [
            t, 
            p.x, p.y, p.z,
            q.x, q.y, q.z, q.w,
            v_lin.x, v_lin.y, v_lin.z,
            v_ang.x, v_ang.y, v_ang.z
        ]
        # Extend with covariance
        row.extend(list(cov))
        
        # Buffer data
        self.data_buffer.append(row)
        self.count += 1
        
        if len(self.data_buffer) >= self.save_interval:
            self.save_to_file()

    def save_to_file(self):
        if not self.data_buffer:
            return
            
        with open(self.output_file, 'a') as f:
            for row in self.data_buffer:
                f.write(','.join(map(str, row)) + '\n')
        
        self.data_buffer = []
        self.get_logger().info(f"Saved {self.save_interval} records to CSV")

    def __del__(self):
        self.save_to_file()

def main(args=None):
    rclpy.init(args=args)
    node = OdomExcelLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_to_file()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
