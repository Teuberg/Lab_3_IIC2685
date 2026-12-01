#!/usr/bin/env python3
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
import numpy as np
from scipy.ndimage import distance_transform_edt
from ament_index_python.packages import get_package_share_directory as pkg_dir
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseArray
from std_msgs.msg import Float64MultiArray
from sensor_msgs.msg import LaserScan
import math


SIGMA_HIT = 0.1
Z_HIT = 1
Z_RANDOM = 0.1
RAY_STEP = 2

class LikelyhoodFieldModel(Node):
    def __init__( self ):
        super().__init__('sensor_model_node')
        
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.world_sub = self.create_subscription(OccupancyGrid, '/world_map', self.map_cb, map_qos)
        self.lidar_sub = self.create_subscription(LaserScan, '/scan', self.sensor_cb, 2)
        self.pose_sub = self.create_subscription(PoseArray, '/poses_hipotesis', self.poses_cb, 5)
        self.probs_pub = self.create_publisher(Float64MultiArray, '/probabilidad_poses', 5)

        self.laser_z = None
        self.likelihood_field = None

    def sensor_cb(self, laser_scan):
        self.z_max = laser_scan.range_max
        ranges = np.array(laser_scan.ranges)[::RAY_STEP]
        angles = (laser_scan.angle_min + np.arange(len(laser_scan.ranges)) * laser_scan.angle_increment)[::RAY_STEP]
        self.laser_z = ranges[ranges < self.z_max]
        self.laser_angles = angles[ranges < self.z_max]

    def map_cb(self, map):
        self.res = map.info.resolution
        self.ox = map.info.origin.position.x
        self.oy = map.info.origin.position.y
        self.width = map.info.width
        self.height = map.info.height
        self.grid = np.array(map.data, dtype=np.int8).reshape((self.height, self.width))

        dist_map = distance_transform_edt(self.grid < 50, sampling=self.res)
        norm_factor = 1.0 / (np.sqrt(2.0 * np.pi) * SIGMA_HIT)
        self.likelihood_field = norm_factor * np.exp(-0.5 * (dist_map / SIGMA_HIT) ** 2)
        self.map_inited = True
        
    def poses_cb(self, pose_array):
        msg = Float64MultiArray()
        if self.likelihood_field is None or self.laser_z is None:
            msg.data = np.ones(len(pose_array.poses)).tolist()
            self.probs_pub.publish(msg)
            return
        prob_list = []
        for pose in pose_array.poses:
            pos_x = pose.position.x
            pos_y = pose.position.y
            yaw = 2*math.atan2(pose.orientation.z, pose.orientation.w)
            x = pos_x + self.laser_z * np.cos(yaw + self.laser_angles)
            y = pos_y + self.laser_z * np.sin(yaw + self.laser_angles)
            col = np.round((x - self.ox) / self.res).astype(int)
            row = np.round((y - self.oy) / self.res).astype(int)
            in_bounds = (row >= 0) & (row < self.height) & (col >= 0) & (col < self.width)
            prob_hit = np.zeros_like(self.laser_z)
            prob_hit[in_bounds] = self.likelihood_field[row[in_bounds], col[in_bounds]]
            q = float(np.sum(np.log(Z_HIT * prob_hit + Z_RANDOM / self.z_max)))
            prob_list.append(q)
        msg.data = prob_list
        self.probs_pub.publish(msg)

if __name__ == '__main__':
    rclpy.init()
    node = LikelyhoodFieldModel()
    rclpy.spin(node)
    rclpy.shutdown()