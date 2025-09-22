#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
import yaml
import os
from enum import Enum
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
import numpy as np

def quaternion_from_euler(roll, pitch, yaw):
    """Convert Euler angles to quaternion (x, y, z, w)"""
    qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
    qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(yaw/2)
    qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
    return [qx, qy, qz, qw]
import time
import threading

class BehaviorState(Enum):
    IDLE = 0
    NAVIGATING = 1
    WAITING = 2
    COMPLETED = 3
    FAILED = 4

class BehaviorTreeBot(Node):
    def __init__(self):
        super().__init__('behavior_tree_bot')
        
        # Create callback group for threading
        self.callback_group = ReentrantCallbackGroup()
        
        # Action client for Navigation2
        self.nav_client = ActionClient(
            self, 
            NavigateToPose, 
            'navigate_to_pose',
            callback_group=self.callback_group
        )
        
        # Wait for action server
        self.get_logger().info('Waiting for Navigation2 action server...')
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('Navigation2 action server not available!')
            return
        self.get_logger().info('Connected to Navigation2 server!')
        
        # State variables
        self.current_state = BehaviorState.IDLE
        self.current_waypoint_index = 0
        self.waypoints = []
        self.wait_time = 80
        self.wait_start_time = None
        self.cycle_count = 0
        self.navigation_future = None
        
        # Publishers
        self.status_pub = self.create_publisher(
            String, 
            '/behavior_tree/status', 
            10
        )
        
        # Load waypoints
        self.load_waypoints()
        
        # Timer for main behavior loop
        self.behavior_timer = self.create_timer(
            0.1, 
            self.behavior_loop,
            callback_group=self.callback_group
        )
        
        # Lock for thread safety
        self.state_lock = threading.Lock()
        
        self.get_logger().info('Behavior Tree Bot initialized!')
        self.get_logger().info(f'Loaded {len(self.waypoints)} waypoints')
        self.get_logger().info(f'Wait time at each position: {self.wait_time} seconds')

    def load_waypoints(self):
        """Load waypoints from YAML configuration file"""
        try:
            # Declare parameter for config path
            self.declare_parameter('config_path', '')
            config_path = self.get_parameter('config_path').get_parameter_value().string_value
            
            if not config_path:
                # Default path relative to package
                package_share = os.path.join(
                    os.path.dirname(__file__), 
                    '../config/waypoints.yaml'
                )
                config_path = os.path.abspath(package_share)
            
            with open(config_path, 'r') as file:
                config = yaml.safe_load(file)
                
            self.waypoints = config.get('waypoints', [])
            self.wait_time = config.get('wait_time', 80)
            
            self.get_logger().info(f'Loaded waypoints from: {config_path}')
            
        except Exception as e:
            self.get_logger().error(f'Failed to load waypoints: {e}')
            # Default waypoints if file loading fails
            self.waypoints = [
                {'name': 'position_1', 'x': 2.0, 'y': 1.0, 'z': 0.0, 'yaw': 0.0},
                {'name': 'position_2', 'x': -2.0, 'y': 2.0, 'z': 0.0, 'yaw': 1.57},
                {'name': 'position_3', 'x': -1.0, 'y': -2.0, 'z': 0.0, 'yaw': 3.14},
                {'name': 'position_4', 'x': 3.0, 'y': -1.0, 'z': 0.0, 'yaw': -1.57},
                {'name': 'origin', 'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}
            ]
            self.get_logger().warn('Using default waypoints')

    def create_nav_goal(self, waypoint):
        """Create a NavigateToPose goal from waypoint data"""
        goal_msg = NavigateToPose.Goal()
        
        # Set header
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        
        # Set position
        goal_msg.pose.pose.position.x = float(waypoint['x'])
        goal_msg.pose.pose.position.y = float(waypoint['y'])
        goal_msg.pose.pose.position.z = float(waypoint['z'])
        
        # Convert yaw to quaternion
        q = quaternion_from_euler(0, 0, waypoint['yaw'])
        goal_msg.pose.pose.orientation.x = q[0]
        goal_msg.pose.pose.orientation.y = q[1]
        goal_msg.pose.pose.orientation.z = q[2]
        goal_msg.pose.pose.orientation.w = q[3]
        
        return goal_msg

    def navigate_to_waypoint(self, waypoint_index):
        """Send navigation goal to Navigation2"""
        if waypoint_index >= len(self.waypoints):
            return False
            
        waypoint = self.waypoints[waypoint_index]
        goal_msg = self.create_nav_goal(waypoint)
        
        self.get_logger().info(
            f"Navigating to {waypoint['name']} at ({waypoint['x']}, {waypoint['y']})"
        )
        
        # Send goal and store future
        self.navigation_future = self.nav_client.send_goal_async(
            goal_msg,
            feedback_callback=self.navigation_feedback_callback
        )
        
        # Add done callback
        self.navigation_future.add_done_callback(self.navigation_response_callback)
        
        with self.state_lock:
            self.current_state = BehaviorState.NAVIGATING
        
        return True

    def navigation_feedback_callback(self, feedback_msg):
        """Handle navigation feedback"""
        # You can add feedback processing here if needed
        pass

    def navigation_response_callback(self, future):
        """Handle navigation goal response"""
        try:
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().error('Navigation goal rejected!')
                with self.state_lock:
                    self.current_state = BehaviorState.FAILED
                return
            
            # Wait for result
            result_future = goal_handle.get_result_async()
            result_future.add_done_callback(self.navigation_result_callback)
            
        except Exception as e:
            self.get_logger().error(f'Navigation goal failed: {e}')
            with self.state_lock:
                self.current_state = BehaviorState.FAILED

    def navigation_result_callback(self, future):
        """Handle navigation result"""
        try:
            result = future.result()
            
            if result.status == 4:  # SUCCEEDED
                waypoint_name = self.waypoints[self.current_waypoint_index]['name']
                self.get_logger().info(f'Reached {waypoint_name}! Starting wait period...')
                
                with self.state_lock:
                    # Start waiting (except at origin - final position)
                    if waypoint_name != 'origin' or self.current_waypoint_index < len(self.waypoints) - 1:
                        self.current_state = BehaviorState.WAITING
                        self.wait_start_time = time.time()
                    else:
                        # Completed full cycle
                        self.current_state = BehaviorState.COMPLETED
            else:
                self.get_logger().warn(f'Navigation failed with status: {result.status}')
                with self.state_lock:
                    self.current_state = BehaviorState.FAILED
                    
        except Exception as e:
            self.get_logger().error(f'Navigation result error: {e}')
            with self.state_lock:
                self.current_state = BehaviorState.FAILED

    def behavior_loop(self):
        """Main behavior tree loop"""
        current_time = time.time()
        
        with self.state_lock:
            current_state = self.current_state
            current_waypoint = self.current_waypoint_index
            cycle_count = self.cycle_count
        
        # Publish current status
        status_msg = String()
        status_msg.data = f"State: {current_state.name}, Waypoint: {current_waypoint}, Cycle: {cycle_count}"
        self.status_pub.publish(status_msg)
        
        if current_state == BehaviorState.IDLE:
            # Start the behavior sequence
            if self.navigate_to_waypoint(self.current_waypoint_index):
                pass  # State already set in navigate_to_waypoint
            else:
                self.get_logger().error('Failed to start navigation')
                
        elif current_state == BehaviorState.WAITING:
            # Wait for specified time
            if self.wait_start_time is None:
                with self.state_lock:
                    self.wait_start_time = current_time
                return
                
            wait_elapsed = current_time - self.wait_start_time
            remaining_time = self.wait_time - wait_elapsed
            
            if remaining_time <= 0:
                # Wait period complete, move to next waypoint
                with self.state_lock:
                    self.current_waypoint_index += 1
                    
                    if self.current_waypoint_index >= len(self.waypoints):
                        # Completed all waypoints
                        self.current_state = BehaviorState.COMPLETED
                    else:
                        # Navigate to next waypoint
                        self.current_state = BehaviorState.IDLE
            else:
                # Still waiting - log progress every 10 seconds
                if int(wait_elapsed) % 10 == 0 and int(wait_elapsed) != int(wait_elapsed - 0.1):
                    self.get_logger().info(f'Waiting... {remaining_time:.0f} seconds remaining')
                    
        elif current_state == BehaviorState.COMPLETED:
            # Full cycle completed, restart
            self.get_logger().info(f'Behavior cycle {cycle_count + 1} completed!')
            with self.state_lock:
                self.cycle_count += 1
                self.current_waypoint_index = 0
                self.current_state = BehaviorState.IDLE
            
            # Brief pause before starting next cycle
            time.sleep(2.0)
            
        elif current_state == BehaviorState.FAILED:
            # Handle failure - retry after a delay
            self.get_logger().warn('Behavior failed. Retrying in 5 seconds...')
            time.sleep(5.0)
            with self.state_lock:
                self.current_state = BehaviorState.IDLE

    def destroy_node(self):
        """Clean shutdown"""
        self.get_logger().info('Shutting down Behavior Tree Bot...')
        if self.navigation_future and not self.navigation_future.done():
            self.navigation_future.cancel()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    
    try:
        bot = BehaviorTreeBot()
        
        # Use MultiThreadedExecutor for better performance
        executor = MultiThreadedExecutor()
        executor.add_node(bot)
        
        try:
            executor.spin()
        finally:
            executor.shutdown()
            bot.destroy_node()
            
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(f'Error in Behavior Tree Bot: {e}')
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()