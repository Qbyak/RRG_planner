#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, PointStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
import math
import time
import os
import csv

from rclpy.parameter import Parameter

class PlannerComparator(Node):
    def __init__(self):
        super().__init__('planner_comparator', 
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        
        self.action_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        
        path_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )
        self.rrg_pub = self.create_publisher(Path, 'path_rrg', path_qos)
        self.navfn_pub = self.create_publisher(Path, 'path_navfn', path_qos)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.goal_sub2 = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, qos)
        self.point_sub = self.create_subscription(PointStamped, '/clicked_point', self.point_callback, 10)
        
        self.current_goal = None
        self.is_processing = False
        self.start_time = 0.0
        
        self.csv_file = '/home/hubert/rrg_planner/paths/planner_results.csv'
        if not os.path.exists(self.csv_file):
            with open(self.csv_file, mode='w', newline='') as file:
                writer = csv.writer(file)
                writer.writerow(['Goal X', 'Goal Y', 'Planner', 'Success', 'Points', 'Length [m]', 'Time [s]'])
        
        self.get_logger().info('=============================================')
        self.get_logger().info('Planner Comparator Node Initialized.')
        self.get_logger().info(f'Results will be saved to: {self.csv_file}')
        self.get_logger().info('Please set a "2D Goal Pose" in RViz to begin.')
        self.get_logger().info('=============================================')

    def point_callback(self, msg):
        # Convert PointStamped to PoseStamped
        pose_msg = PoseStamped()
        pose_msg.header = msg.header
        pose_msg.pose.position = msg.point
        pose_msg.pose.orientation.w = 1.0 # Default orientation
        self.goal_callback(pose_msg)

    def calculate_path_length(self, path_msg):
        length = 0.0
        for i in range(1, len(path_msg.poses)):
            p1 = path_msg.poses[i-1].pose.position
            p2 = path_msg.poses[i].pose.position
            length += math.hypot(p2.x - p1.x, p2.y - p1.y)
        return length

    def goal_callback(self, msg):
        if self.is_processing:
            self.get_logger().warn('Already processing a goal. Please wait...')
            return
            
        self.get_logger().info(f'\n--- Received new goal: x={msg.pose.position.x:.2f}, y={msg.pose.position.y:.2f} ---')
        self.current_goal = msg
        self.is_processing = True
        
        # Start the sequence: First request RRG, then NavFn
        self.request_rrg_path()

    def request_rrg_path(self):
        self.get_logger().info('1. Requesting path from GridBased (RRG)...')
        self.send_request("GridBased", self.handle_rrg_response)

    def request_navfn_path(self):
        self.get_logger().info('2. Requesting path from NavFn...')
        self.send_request("NavFn", self.handle_navfn_response)

    def send_request(self, planner_id, callback):
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('Action server /compute_path_to_pose not available! Is Nav2 running?')
            self.is_processing = False
            return

        goal_msg = ComputePathToPose.Goal()
        goal_msg.goal = self.current_goal
        goal_msg.planner_id = planner_id
        goal_msg.use_start = False # Let Nav2 use current robot pose as start
        
        self.start_time = time.time()
        future = self.action_client.send_goal_async(goal_msg)
        future.add_done_callback(lambda f: self.goal_response_callback(f, callback, planner_id))

    def goal_response_callback(self, future, result_callback, planner_id):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn(f'Goal rejected by {planner_id}')
            self.is_processing = False
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(lambda f: result_callback(f, planner_id))

    def handle_rrg_response(self, future, planner_id):
        self.process_result(future.result().result, planner_id, self.rrg_pub)
        # Chain the next request
        self.request_navfn_path()

    def handle_navfn_response(self, future, planner_id):
        self.process_result(future.result().result, planner_id, self.navfn_pub)
        self.is_processing = False
        self.get_logger().info('\nComparison complete. Ready for next goal.')

    def process_result(self, result, planner_id, publisher):
        computation_time = time.time() - self.start_time
        goal_x = self.current_goal.pose.position.x if self.current_goal else 0.0
        goal_y = self.current_goal.pose.position.y if self.current_goal else 0.0
        success = False
        points = 0
        path_length = 0.0

        if result.path and len(result.path.poses) > 0:
            success = True
            points = len(result.path.poses)
            path_length = self.calculate_path_length(result.path)
            self.get_logger().info(f'>> [{planner_id}] SUCCESS | Points: {points:4} | Length: {path_length:6.2f} m | Time: {computation_time:6.4f} s')
            
            # Ensure frame_id is correct for RViz
            result.path.header.frame_id = 'map'
            publisher.publish(result.path)
        else:
            self.get_logger().warn(f'>> [{planner_id}] FAILED to find a valid path.')

        try:
            with open(self.csv_file, mode='a', newline='') as file:
                writer = csv.writer(file)
                writer.writerow([round(goal_x, 2), round(goal_y, 2), planner_id, success, points, round(path_length, 2), round(computation_time, 4)])
        except Exception as e:
            self.get_logger().error(f'Failed to write to CSV: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = PlannerComparator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down comparator node.')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
