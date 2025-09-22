#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from scipy.spatial.transform import Rotation as R
import time

class PatrolNode(Node):
    def __init__(self):
        super().__init__('patrol_node')
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        
        # Define waypoints (x, y, yaw)
        self.waypoints = [
            (-2.0, -8.0, 0.0),    # Position 1
            (0.0, -6.0, 1.57),    # Position 2
            (2.0, -8.0, 3.14),    # Position 3
            (0.0, -12.0, -1.57),  # Position 4
            (-4.57, -10.0, 0.0)   # Return to origin
        ]
        
        self.current_waypoint = 0
        self.wait_time = 80  # seconds
        
        # Wait for action server
        self.get_logger().info('Waiting for navigation action server...')
        self.nav_client.wait_for_server()
        
        # Start patrol
        self.start_patrol()
    
    def create_pose_stamped(self, x, y, yaw):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.position.z = 0.0

        # Convert yaw to quaternion using scipy
        q = R.from_euler('z', yaw).as_quat()  # returns [x, y, z, w]
        pose.pose.orientation.x = q[0]
        pose.pose.orientation.y = q[1]
        pose.pose.orientation.z = q[2]
        pose.pose.orientation.w = q[3]

        return pose
    
    def start_patrol(self):
        if self.current_waypoint < len(self.waypoints):
            x, y, yaw = self.waypoints[self.current_waypoint]
            self.get_logger().info(f'Navigating to waypoint {self.current_waypoint + 1}: ({x}, {y}, {yaw})')
            
            goal_msg = NavigateToPose.Goal()
            goal_msg.pose = self.create_pose_stamped(x, y, yaw)
            
            future = self.nav_client.send_goal_async(goal_msg)
            future.add_done_callback(self.goal_response_callback)
    
    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().info('Goal rejected')
            return
        
        self.get_logger().info('Goal accepted')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.goal_result_callback)
    
    def goal_result_callback(self, future):
        result = future.result().result
        self.get_logger().info(f'Navigation result: {result}')
        
        # If not at the last waypoint (origin), wait before next move
        if self.current_waypoint < len(self.waypoints) - 1:
            self.get_logger().info(f'Waiting {self.wait_time} seconds at waypoint {self.current_waypoint + 1}')
            time.sleep(self.wait_time)
        
        self.current_waypoint += 1
        
        if self.current_waypoint < len(self.waypoints):
            self.start_patrol()
        else:
            self.get_logger().info('Patrol completed! Returned to origin.')

def main(args=None):
    rclpy.init(args=args)
    patrol_node = PatrolNode()
    rclpy.spin(patrol_node)
    patrol_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()