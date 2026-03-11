#!/usr/bin/env python3

import math
import time

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
#from tf_transformations import quaternion_from_euler


class SequentialNavTest(Node):
    def __init__(self):
        super().__init__('sequential_nav_test')
        
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.get_logger().info('Waiting for Nav2 action server...')
        self.client.wait_for_server()
        self.get_logger().info('Nav2 action server ready')

        self.run_sequence()

    def make_pose(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x
        pose.pose.position.y = y

        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        return pose

    def send_goal(self, pose):
        goal = NavigateToPose.Goal()
        goal.pose = pose

        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future)

        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected')
            return False

        self.get_logger().info('Goal accepted, waiting for result...')
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)

        return True

    def run_sequence(self):
        i = 0
        for i in range (0,3):
            self.send_goal(self.make_pose(-46.2362, 73.379, -1.29229)) #main entrance
            time.sleep(1.0)
            self.send_goal(self.make_pose(-51.2816, 68.0833, -3.08686)) #front main entrance
            time.sleep(1.0)
            self.send_goal(self.make_pose(-55.4247, 72.4208, 1.56608)) #main entrance
            time.sleep(1.0)
            self.send_goal(self.make_pose(-50.5007, 77.558, -0.357111)) #second hall
            time.sleep(1.0)
            
        
        #self.send_goal(self.make_pose(20.0, 20.0, math.pi))
        #time.sleep(1.0)
        #self.send_goal(self.make_pose(15.0, 15.0, math.pi))

def main():
    rclpy.init()
    node = SequentialNavTest()
    rclpy.shutdown()

if __name__ == '__main__':
    main()


