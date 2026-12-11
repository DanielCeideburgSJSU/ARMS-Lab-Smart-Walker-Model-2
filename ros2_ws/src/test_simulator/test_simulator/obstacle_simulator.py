#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import Pose
import numpy as np
import time

class LabMapPublisher(Node):
    def __init__(self):
        super().__init__('lab_map_publisher')

        # 1. Configure QoS to be "Transient Local" (Latched)
        # This ensures new subscribers (like RViz) get the latest map immediately
        qos_profile = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        # 2. Create Publisher
        self.publisher_ = self.create_publisher(OccupancyGrid, 'map', qos_profile)
        
        # 3. Map Parameters
        self.resolution = 0.05  # meters per cell
        self.width_m = 12     # meters wide
        self.height_m = 9     # meters tall
        
        self.width_px = int(self.width_m / self.resolution)
        self.height_px = int(self.height_m / self.resolution)

        # 4. Create a timer to republish occasionally (optional if latched, but good for safety)
        self.timer = self.create_timer(2.0, self.publish_map)
        
        # Generate the map once
        self.map_msg = self.generate_lab_room()
        self.get_logger().info("Lab Map Generated and Ready to Publish.")
        self.publish_map()

    def publish_map(self):
        # Update timestamp
        self.map_msg.header.stamp = self.get_clock().now().to_msg()
        self.publisher_.publish(self.map_msg)

    def generate_lab_room(self):
        # Initialize grid with 0 (Free space)
        # Using -1 for unknown is also valid, but 0 makes for a cleaner visual demo
        grid = np.zeros((self.height_px, self.width_px), dtype=np.int8)

        # --- DRAWING LOGIC ---
        
        # Helper: Convert meters to pixels
        def to_px(meters):
            return int(meters / self.resolution)

        # 1. Exterior Walls (Value 100 = Occupied)
        grid[0:to_px(0.2), :] = 100          # Bottom wall
        grid[-to_px(0.2):, :] = 100          # Top wall
        grid[:, 0:to_px(0.2)] = 100          # Left wall
        grid[:, -to_px(0.2):] = 100          # Right wall

        # 2. Doorway (Clear a gap in the bottom wall)
        # Door is 1.5m wide, centered
        mid_x = self.width_px // 2
        door_half_width = to_px(0.75)
        grid[0:to_px(0.2), mid_x - door_half_width : mid_x + door_half_width] = 0

        # 3. Lab Benches (Long Rectangles)
        # Bench 1: Left side
        b_x_start = to_px(2.0)
        b_x_end = to_px(3.5)
        b_y_start = to_px(2.0)
        b_y_end = to_px(6.0)
        grid[b_y_start:b_y_end, b_x_start:b_x_end] = 100

        # Bench 2: Right side
        b2_x_start = to_px(6.5)
        b2_x_end = to_px(8.0)
        grid[b_y_start:b_y_end, b2_x_start:b2_x_end] = 100

        # 4. Chairs (Small squares near benches)
        chair_size = to_px(0.4)
        chair_dist = to_px(0.6) # Distance from bench
        
        # Add chairs along the left bench
        for y_m in [2.5, 3.5, 4.5, 5.5]:
            y_px = to_px(y_m)
            # Chair to the right of the left bench
            grid[y_px:y_px+chair_size, b_x_end+to_px(0.1):b_x_end+to_px(0.1)+chair_size] = 100
            
        # Add chairs along the right bench
        for y_m in [2.5, 3.5, 4.5, 5.5]:
            y_px = to_px(y_m)
            # Chair to the left of the right bench
            grid[y_px:y_px+chair_size, b2_x_start-to_px(0.1)-chair_size:b2_x_start-to_px(0.1)] = 100

        # 5. Instructor's Desk (Top center)
        grid[to_px(6.5):to_px(7.0), to_px(4.0):to_px(6.0)] = 100

        # --- MESSAGE POPULATION ---
        
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'
        
        # MetaData
        msg.info.resolution = self.resolution
        msg.info.width = self.width_px
        msg.info.height = self.height_px
        
        # Origin (Pose of the bottom-left pixel relative to map frame)
        origin = Pose()
        origin.position.x = -self.width_m /1.2 
        origin.position.y = -self.height_m /1.2
        origin.position.z = 0.0
        msg.info.origin = origin

        # Data
        # ROS expects row-major, flattened array (int8)
        # 0 = Free, 100 = Occupied, -1 = Unknown
        msg.data = grid.flatten().tolist()
        
        return msg

def main(args=None):
    rclpy.init(args=args)
    node = LabMapPublisher()
    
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