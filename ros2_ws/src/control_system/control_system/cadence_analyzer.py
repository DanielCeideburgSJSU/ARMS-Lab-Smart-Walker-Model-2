"""
Cadence Analyzer node for ROS.

This module provides the `CadenceCalculator` which subscribes to a filtered
LiDAR scan, clusters detections into two legs, publishes a masked scan showing
only leg returns, and estimates walking cadence for each leg using an FFT-based
method. Results are published on ROS topics for downstream consumers.

Key topics:
- Input: `/scan_filtered` (`sensor_msgs/LaserScan`)
- Output masked legs scan: `/scan_legs` (`sensor_msgs/LaserScan`)
- Output cadence estimates: `Cadence_left`, `Cadence_right` (`std_msgs/Float32`)
- Debug leg positions: `left_leg`, `right_leg` (`std_msgs/Float32`)
"""

import numpy as np
from sklearn.cluster import DBSCAN, KMeans
import matplotlib.pyplot as plt
import time
import rclpy
from rclpy.node import Node
from rclpy.publisher import Publisher
from rclpy.qos import SensorDataQoS
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32
from typing import List, Tuple


class CadenceCalculator(Node):
    """Estimate walking cadence by clustering leg detections from LiDAR.

    Responsibilities:
    - Buffer incoming `LaserScan` messages.
    - Restrict scan to angular windows likely containing legs.
    - Cluster detections into left/right leg positions.
    - Maintain a sliding window of leg positions.
    - Compute cadence via FFT and publish per-leg estimates.

    Attributes:
    - pending_scans: buffered scans awaiting processing.
    - left_leg, right_leg: sliding windows of x-position estimates (meters).
    - window: number of samples kept per leg for FFT analysis.
    - current_sample: counter to throttle FFT execution.
    - left_cadence_values, right_cadence_values: history of published cadence.
    - leg_scan_publisher: publisher for masked scan showing only leg returns.
    """
    def __init__(self) -> None:
        super().__init__('cadence_calculator')
        #Parameters
        self.declare_parameter('window_size',30)
        self.declare_parameter('sampling_rate',5.7)  #Hz
        self.pending_scans:List[LaserScan] = []
        self.left_leg: List[float] = []
        self.right_leg: List[float] = []
        self.window: int = self.get_parameter('window_size').value
        self.fs: float = self.get_parameter('sampling_rate').value
        self.current_sample: int = 0
        self.left_cadence_values: List[float] = []
        self.right_cadence_values: List[float] = []
        self.leg_scan_publisher = self.create_publisher(LaserScan, "/scan_legs", 1)
        self.pub_left = self.create_publisher(Float32, 'cadence_left', 10) #Declares that your node is publishing to the "Cadence" topic
        self.pub_right = self.create_publisher(Float32, 'cadence_right', 10)
        self.pub_leg_left = self.create_publisher(Float32, "left_leg", 2)
        self.pub_leg_right = self.create_publisher(Float32, "right_leg", 2)
        self.laser_scan_sub = self.create_subscription(LaserScan, "/scan_filtered", self.scan_callback, SensorDataQoS())
        self.main_loop = self.create_timer(1/30, self.loop)  # 30 Hz

    #Solving for the walking cadence of user
    #Things to consider adding: 
    #Y position is only considered, but consider using x values for cadence

    #Grouping points into 2 clusters 
    def cluster_find(self, collisions: List[Tuple[float, float]], left_leg: List[float], right_leg: List[float]) -> None:
        """Cluster detection points into two legs and append x-positions.

        Parameters:
        - collisions: list of `(dx, dy)` points derived from the scan.
        - left_leg: list to append the inferred left-leg x-position.
        - right_leg: list to append the inferred right-leg x-position.

        Behavior:
        - Uses `KMeans(n_clusters=2)` to split detections into two groups.
        - Determines which cluster is left/right by comparing cluster centers
          along the x-axis (`center[:,0]`). The greater x is treated as left.
        - Appends the corresponding x-position centroids to the provided lists.
        """
        if len(collisions) < 2:
            return
        cluster=KMeans(n_clusters=2,random_state=0,n_init=1).fit(collisions)         
        center=cluster.cluster_centers_ #Centroid of each cluster
        #Check for which cluster belongs to which leg and assign position to list 
        if center[0,0]>center[1,0]:
            left_position=center[0,0]
            right_position=center[1,0]
            left_leg.append(left_position)
            right_leg.append(right_position)

        if center[0,0]<center[1,0]:
            left_position=center[1,0]
            right_position=center[0,0]
            left_leg.append(left_position)
            right_leg.append(right_position)
        
        #print(left_position, right_position)
            
    #Calculate distance from LiDAR 
    def process_scan(self, msg: LaserScan, angle_constraints: List[List[float]] = [[-np.pi,-np.pi*0.75],[np.pi*0.75,np.pi]]) -> List[Tuple[float, float]]:
        """Filter a scan to angular windows and return Cartesian detections.

        Parameters:
        - msg: incoming `LaserScan` message to process.
        - angle_constraints: list of `[min_angle, max_angle]` windows (radians)
          within which detections are considered legs.

        Returns:
        - collisions: list of `(dx, dy)` points for ranges within constraints
          that are finite, converted using the scan angle and range.

        Side effects:
        - Publishes a modified scan on `/scan_legs` where ranges outside
          constraints are set to `inf` to visually isolate leg regions.
        """
        #print(rospy.Time.now().to_sec(),",")
        collisions = []
        bounds = []
        new_ranges = []
        for constraint in angle_constraints:
            lower_bound = int((constraint[0] - msg.angle_min)/msg.angle_increment)
            upper_bound = int((constraint[1] - msg.angle_min)/msg.angle_increment)
            bounds.append([lower_bound,upper_bound])
        
        for i in range(len(msg.ranges)):
            in_bounds = False
            for bound in bounds:
                if bound[0] <= i <= bound[1]:
                    in_bounds = True
            if in_bounds:
                new_ranges.append(msg.ranges[i])
                if msg.ranges[i] == float('inf') or msg.ranges[i] == float('-inf'):
                    continue
                angle = msg.angle_min + i * msg.angle_increment
                dx = msg.ranges[i] * np.cos(angle)
                dy = msg.ranges[i] * np.sin(angle)
                collisions.append((dx, dy))
            else:
                new_ranges.append(float("inf"))
        msg.ranges = new_ranges
        self.leg_scan_publisher.publish(msg)
        return collisions

    def scan_callback(self, msg: LaserScan) -> None:
        """ROS subscriber callback: buffer the incoming scan for processing."""
        self.pending_scans.append(msg)
    
    def analyze_leg(self, leg_data: List[float], cadence_values: List[float], pub: Publisher) -> None:
        """Compute cadence for a leg using FFT magnitude spectrum.

        Parameters:
        - leg_data: list of x-position samples (length `self.window`).
        - cadence_values: list to append the selected dominant frequency (Hz).
        - pub: `rclpy.publisher.Publisher` to publish the latest cadence (`Float32`).

        Method:
        - Compute FFT magnitude of the leg trajectory sampled at `fs=5.7 Hz`.
        - Normalize magnitudes, discard components below 0.05 relative power.
        - Select the highest-amplitude frequency (avoid zero if present).
        - Append and publish the chosen dominant frequency as cadence.
        """
        L=len(leg_data)
        fs=self.fs  #Sampling frequency
        tstep=1/fs  #Sample time intervals
        leg_data
        y=np.fft.fft(leg_data)  #FFT of x position 
        y=np.abs(y)
        y = y/np.max(y)
        f=np.fft.fftfreq(len(y),1/fs)   #Frequencies
        y = y[:int(len(y)/2)]   #Only considering positive half
        f = f[:int(len(f)/2)]   
        f = f[y > 0.05]
        y = y[y > 0.05]
        sort_indices = np.argsort(y) #Sorting indices from largest to smallest
        max_amp = y[sort_indices[-5:]]
        max_freq = f[sort_indices[-5:]]
        #print(max_freq)

        if len(max_freq) == 1:
            cadence_values.append(max_freq[0])
            pub.publish(Float32(data=cadence_values[-1]))
        elif max_freq[-1]== 0:
            cadence_values.append(max_freq[-2])
            pub.publish(Float32(data=cadence_values[-1]))
        else:
            cadence_values.append(max_freq[-1])
            pub.publish(Float32(data=cadence_values[-1]))
        print(cadence_values[-1])

    def loop(self) -> None:
        """Main ROS loop: subscribe, process scans, and publish cadence.

        Behavior:
        - Initializes ROS node and publishers for cadence and leg positions.
        - Subscribes to `/scan_filtered` for incoming leg detections.
        - For each buffered scan, filters angles, clusters into legs, updates
          sliding windows, and publishes current leg x-positions.
        - Every `self.window//4` new samples, runs `analyze_leg()` for both
          legs and publishes `Cadence_left` and `Cadence_right`.
        - Runs at `30 Hz` until shutdown.
        """
        if len(self.pending_scans) > 0:
            scan = self.pending_scans.pop(0)
            collisions = self.process_scan(scan)
            self.cluster_find(collisions,self.left_leg,self.right_leg)
            self.pub_leg_left.publish(Float32(data=self.left_leg[-1]))
            self.pub_leg_right.publish(Float32(data=self.right_leg[-1]))
            if len(self.left_leg)>self.window:
                self.left_leg.pop(0)
                self.right_leg.pop(0)
            self.current_sample += 1
        if len(self.left_leg) == self.window and self.current_sample%(self.window//4) == 0 and self.current_sample != 0: #Making sure to only use FFT after every 20 points
            self.analyze_leg(self.right_leg,self.right_cadence_values,self.pub_right)
            self.analyze_leg(self.left_leg,self.left_cadence_values,self.pub_left)
            self.current_sample = 0

                
def main(args=None):
    rclpy.init(args=args)
    cadence_calculator = CadenceCalculator()
    try:
        rclpy.spin(cadence_calculator)
    except KeyboardInterrupt:
        pass
    finally:
        cadence_calculator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown() 

if __name__ == "__main__":
    main()

    










