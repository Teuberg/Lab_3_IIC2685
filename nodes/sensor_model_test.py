#!/usr/bin/env python3
import rclpy
import numpy as np
from ament_index_python.packages import get_package_share_directory as pkg_dir
from rclpy.node import Node
from geometry_msgs.msg import PoseArray
from geometry_msgs.msg import Pose
from std_msgs.msg import Float64MultiArray
import matplotlib.image as mpimg
import matplotlib.pyplot as plt
import os
import time


class LikelyhoodFieldModelTest(Node):
    def __init__( self ):
        super().__init__('sensor_model_test_node')
        self.pose_pub = self.create_publisher(PoseArray, '/poses_hipotesis', 5)
        self.probs_sub = self.create_subscription(Float64MultiArray, '/probabilidad_poses', self.sensor_cb, 5)
        self.init_pose_sub = self.create_subscription(Pose, '/initial_pose', self.send_poses, 5)
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(8, 6))
        map_path = os.path.join(pkg_dir('lab3'), 'config', 'mapa.pgm')
        self.img = np.flipud(mpimg.imread(map_path))
        self.ax.imshow(self.img, cmap="gray", origin="lower", extent=[0, 2.7, 0, 2.7], aspect="equal")
        plt.show(block=False)
        plt.pause(0.01)
        self.x = []
        self.y = []

    def send_poses(self, pose_msg):
        time.sleep(0.5)
        self.x = []
        self.y = []
        poses = PoseArray()
        for x in np.linspace(0, 2.7, 100):
            for y in np.linspace(0, 2.7, 100):
                pose = Pose()
                pose.position.x, pose.position.y = (float(x), float(y))
                pose.orientation = pose_msg.orientation
                self.x.append(x)
                self.y.append(y)
                poses.poses.append(pose)
        self.pose_pub.publish(poses)
        self.get_logger().info("Poses enviadas")

    def sensor_cb(self, probs_msg):
        probs = np.array(probs_msg.data)
        probs = np.interp(probs, (probs.min(), probs.max()), (0, 50))
        self.ax.clear()
        self.ax.imshow(self.img, cmap="gray", origin="lower", extent=[0, 2.7, 0, 2.7], aspect="equal")
        self.ax.scatter(self.x, self.y, color="red", s=probs)
        self.fig.canvas.draw()
        plt.pause(0.05)
        self.get_logger().info("Grafico Creado")


if __name__ == '__main__':
    rclpy.init()
    node = LikelyhoodFieldModelTest()
    rclpy.spin(node)
    rclpy.shutdown()