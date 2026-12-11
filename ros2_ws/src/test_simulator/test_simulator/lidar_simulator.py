#!/usr/bin/env python3
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_ros import TransformListener, Buffer
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException

class LidarSimulator(Node):

    def __init__(self):
        super().__init__('lidar_simulator')

        # Parameters
        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('base_frame', 'laser')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('update_rate', 10.0)
        self.declare_parameter('angle_min', -math.pi)
        self.declare_parameter('angle_max', math.pi)
        self.declare_parameter('angle_increment', math.pi / 180.0) # 1 degree
        self.declare_parameter('range_min', 0.1)
        self.declare_parameter('range_max', 10.0)

        self.scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
        self.base_frame = self.get_parameter('base_frame').get_parameter_value().string_value
        self.map_frame = self.get_parameter('map_frame').get_parameter_value().string_value
        self.update_rate = self.get_parameter('update_rate').get_parameter_value().double_value
        self.angle_min = self.get_parameter('angle_min').get_parameter_value().double_value
        self.angle_max = self.get_parameter('angle_max').get_parameter_value().double_value
        self.angle_increment = self.get_parameter('angle_increment').get_parameter_value().double_value
        self.range_min = self.get_parameter('range_min').get_parameter_value().double_value
        self.range_max = self.get_parameter('range_max').get_parameter_value().double_value

        # Publishers and Subscribers
        qos_profile = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.scan_pub = self.create_publisher(LaserScan, self.scan_topic, qos_profile)

        qos_map = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = self.create_subscription(OccupancyGrid, 'map', self.map_callback, qos_map)

        # TF Buffer
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Map storage
        self.map_data = None
        self.map_info = None

        # Timer
        self.timer = self.create_timer(1.0 / self.update_rate, self.timer_callback)

        self.get_logger().info('Lidar Simulator Node Initialized')

    def map_callback(self, msg):
        self.get_logger().info('Map received')
        self.map_info = msg.info
        # Convert map data to numpy array
        # OccupancyGrid data is row-major, starting from (0,0)
        self.map_data = np.array(msg.data, dtype=np.int8).reshape((msg.info.height, msg.info.width))

    def timer_callback(self):
        if self.map_data is None:
            return

        # Get current robot pose from TF
        try:
            trans = self.tf_buffer.lookup_transform(
                self.map_frame,
                self.base_frame,
                rclpy.time.Time())
        except (LookupException, ConnectivityException, ExtrapolationException):
            return

        # Extract robot position and orientation
        rx = trans.transform.translation.x
        ry = trans.transform.translation.y
        
        # Quaternion to Yaw
        q = trans.transform.rotation
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        ryaw = math.atan2(siny_cosp, cosy_cosp)

        # Generate Scan
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self.base_frame
        scan.angle_min = self.angle_min
        scan.angle_max = self.angle_max
        scan.angle_increment = self.angle_increment
        scan.time_increment = 0.0
        scan.scan_time = 1.0 / self.update_rate
        scan.range_min = self.range_min
        scan.range_max = self.range_max

        ranges = []
        
        num_readings = int(round((self.angle_max - self.angle_min) / self.angle_increment))
        
        # Precompute resolution and limits
        res = self.map_info.resolution
        origin_x = self.map_info.origin.position.x
        origin_y = self.map_info.origin.position.y
        width = self.map_info.width
        height = self.map_info.height
        
        # Optimization: step size
        step_size = res # Step size of 1 pixel roughly
        
        for i in range(num_readings):
            angle = self.angle_min + (i * self.angle_increment) + ryaw
            
            # Simple Ray Casting
            dist = 0.0
            hit = False
            
            cx = rx
            cy = ry
            
            cos_a = math.cos(angle)
            sin_a = math.sin(angle)
            
            while dist < self.range_max:
                dist += step_size
                cx += step_size * cos_a
                cy += step_size * sin_a
                
                # Check bounds
                gx = int((cx - origin_x) / res)
                gy = int((cy - origin_y) / res)
                
                if gx < 0 or gx >= width or gy < 0 or gy >= height:
                    # Off map
                    dist = float('inf')
                    break
                
                # Check occupancy (threshold 50 for obstacle)
                if gx >= 0 and gx < width and gy >= 0 and gy < height:
                    cell_val = self.map_data[gy, gx]
                    if cell_val > 50:
                        hit = True
                        break
            
            if not hit:
                dist = float('inf')
            
            ranges.append(dist)

        scan.ranges = ranges
        self.scan_pub.publish(scan)

def main(args=None):
    rclpy.init(args=args)
    node = LidarSimulator()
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
