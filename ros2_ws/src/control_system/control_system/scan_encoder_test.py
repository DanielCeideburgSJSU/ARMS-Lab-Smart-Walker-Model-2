import numpy as np
from AFO import Cluster, main_loop
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64, Bool
from sensor_msgs.msg import LaserScan
from sensor_msgs.msg import JointState



def process_scan(self, angle_min, angle_increment, ranges, angle_offset=0):
    """
    Processes LiDAR scan data to extract collision points within a specified distance range.
    Vectorized for high-speed robotics execution.
    """
    # 1. Convert to numpy array dynamically if it isn't already
    ranges = np.asarray(ranges)
    
    # 2. Dynamically calculate all angles across the entire array (No hardcoding!)
    angles = angle_min + np.arange(len(ranges)) * angle_increment + angle_offset
    
    # 3. Create a strict boolean mask to isolate valid leg points
    # Strips out NaNs, Infs, and enforces your distance boundaries
    valid_mask = (
        np.isfinite(ranges) & 
        (~np.isnan(ranges)) & 
        (ranges > self.min_dist) & 
        (ranges < self.max_dist)
    )
    
    # 4. Extract only the valid data payloads
    valid_ranges = ranges[valid_mask]
    valid_angles = angles[valid_mask]
    
    # If no points match (e.g. empty room or out of box), return empty array safely
    if len(valid_ranges) == 0:
        return np.empty((0, 2))
        
    # 5. Vectorized Trigonometry (Calculates all X and Y coordinates instantly)
    dx = valid_ranges * np.cos(valid_angles)
    dy = valid_ranges * np.sin(valid_angles)
    
    # 6. Stack into a clean (N, 2) array of XY coordinates
    collisions = np.column_stack((dx, dy))
    
    return collisions


class walker_control_node(Node):
    def __init__(self):
        super().__init__('scan_encoder_test')

        self.current_scan = None
        self.encoder = None

        # 3. Publishers
        self.pub_shutdown = self.create_publisher(Bool, '/shutdown', 1)
        
        # 4. Subscribers (Note the QoS profile for LiDAR)
        self.create_subscription(LaserScan, '/scan_legs_filtered', self.scan_callback, qos_profile_sensor_data)
        self.create_subscription(JointState, '/encoder_data', self.encoder_callback, 1)

        #rospy.on_shutdown(stop_motors)

        self.get_logger().info("=" * 50)
        self.get_logger().info("Controller engaged. Please Begin Walking Calibrating Your Walking Style.")
        self.get_logger().info("=" * 50)        

        self.cluster = Cluster()
        self.main = main_loop()

        self.timer = self.create_timer(1.0 / self.main.fs, self.control_loop_callback)


    def scan_callback(self, msg):
        self.current_scan = msg

    def encoder_callback(self, msg):
        self.encoder = msg

    #The Control Loop Timer (Replaces the while loop)
    def control_loop_callback(self):
        if self.current_scan is None:
            self.get_logger().info("no scan")
            return
        
        if self.encoder is None:
            self.get_logger().info("no encoder data")
            return
        self.encoder_velocity = (self.encoder.velocity[0] + self.encoder.velocity[1]) / 2.0
        collisions = self.cluster.process_scan(self.current_scan.angle_min,self.current_scan.angle_increment,self.current_scan.ranges,0) 
        self.raw_left, self.raw_right, self.isoccluded= self.cluster.cluster_find(collisions)
        if self.raw_left is None or self.raw_right is None:
            return

def main(args=None):
    # Initialize the ROS2 Python client library
    import rclpy
    rclpy.init(args=args)
    
    # Instantiate your custom node
    node = walker_control_node()
    
    try:
        # Spin keeps the node alive, listening to callbacks and executing the timer
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down walker control node safely...")
    finally:
        # Destroy the node explicitly and shutdown the client library
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()