"""PC5 localization sidecar. Both LIO inputs are already in odom."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import time

import message_filters
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster

from realworld.localization.registration import MapMatcher
from realworld.visualization.h1_2_viewer.pointcloud import cloud_xyz


def matrix(pose):
    p, q = pose.position, pose.orientation
    out = np.eye(4)
    out[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    out[:3, 3] = p.x, p.y, p.z
    return out


def as_tf(pose, parent, child, stamp):
    msg = TransformStamped()
    msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, parent, child
    p, q = msg.transform.translation, msg.transform.rotation
    p.x, p.y, p.z = pose[:3, 3].tolist()
    q.x, q.y, q.z, q.w = Rotation.from_matrix(pose[:3, :3]).as_quat().tolist()
    return msg


class Localization(Node):
    def __init__(self):
        super().__init__('h1_localization')
        directory = self.declare_parameter('map_directory', '').value
        self.matcher = MapMatcher.load(directory)
        self.tf = TransformBroadcaster(self)
        self.output = self.create_publisher(Odometry, '/h1/localization/odometry', 5)
        self.clouds = deque(maxlen=5)
        self.correction = None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.job = None
        self.last_match = -np.inf
        self.job_stamp = None
        self.correction_stamp = None
        self.correction_at = -np.inf
        self.last_sync_at = -np.inf
        self.last_publish_at = -np.inf
        prefix = '/lio_sam/mapping/'
        inputs = [message_filters.Subscriber(self, kind, prefix + topic,
                                             qos_profile=qos_profile_sensor_data)
                  for kind, topic in [(Odometry, 'odometry'), (PointCloud2, 'cloud_registered')]]
        self.sync = message_filters.TimeSynchronizer(inputs, 10)
        self.sync.registerCallback(self.update)
        self.fused_sub = self.create_subscription(
            msg_type=Odometry, topic='/odometry/imu', callback=self.on_fused_odom,
            qos_profile=qos_profile_sensor_data)
        self.get_logger().info(f'Loaded {directory}, searching for map alignment')

    def update(self, odom, cloud):
        stamp = odom.header.stamp
        now = stamp.sec + stamp.nanosec * 1e-9
        sensor = matrix(odom.pose.pose)
        self.last_sync_at = time.monotonic()
        self.clouds.append(cloud_xyz(cloud))
        if self.job is not None and self.job.done():
            result = self.job.result()
            if (result is None) != (self.correction is None):
                self.get_logger().info('Searching for alignment' if result is None else 'Map aligned')
            self.correction, self.job = result, None
            self.correction_stamp = self.job_stamp if result is not None else None
            self.correction_at = time.monotonic() if result is not None else -np.inf
        if self.job is None and len(self.clouds) == self.clouds.maxlen and now - self.last_match >= 1.:
            self.last_match = now
            self.job_stamp = now
            self.job = self.worker.submit(self.matcher.match, np.vstack(self.clouds),
                                          sensor[:3, 3], self.correction)

    def on_fused_odom(self, odom):
        """Apply fresh map alignment to high-rate LIO fused odometry."""
        mono = time.monotonic()
        if (self.correction is None or self.correction_stamp is None or
                mono - self.last_sync_at > 0.75 or mono - self.correction_at > 2.5 or
                mono - self.last_publish_at < 0.05):
            return
        stamp = odom.header.stamp
        stamp_sec = stamp.sec + stamp.nanosec * 1e-9
        age = self.get_clock().now().nanoseconds * 1e-9 - stamp_sec
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        values = np.array([p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        if (odom.header.frame_id != 'odom' or odom.child_frame_id != 'odom_imu' or
                not np.isfinite(values).all() or not 0.9 <= np.dot(values[3:], values[3:]) <= 1.1 or
                not -0.1 <= age <= 0.25 or stamp_sec < self.correction_stamp or
                stamp_sec - self.correction_stamp > 2.5):
            return
        sensor = matrix(odom.pose.pose)
        child = 'h1_lio_sensor'
        self.tf.sendTransform([as_tf(self.correction, 'map', 'odom', stamp),
                               as_tf(sensor, 'odom', child, stamp)])
        msg = Odometry()
        msg.header.frame_id, msg.header.stamp, msg.child_frame_id = 'map', stamp, child
        pose = self.correction @ sensor
        p = msg.pose.pose.position
        p.x, p.y, p.z = pose[:3, 3].tolist()
        q = msg.pose.pose.orientation
        q.x, q.y, q.z, q.w = Rotation.from_matrix(pose[:3, :3]).as_quat().tolist()
        self.output.publish(msg)
        self.last_publish_at = mono


def main():
    rclpy.init()
    node = Localization()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.worker.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
