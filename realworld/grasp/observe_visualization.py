"""Publish the task's accepted observation, independently of live tracking."""
import numpy as np
from scipy.spatial.transform import Rotation

TOPIC = '/h1_2/grasp/observe_object_pose'


def accepted_pose_in_pelvis(adapter):
    """Use the measured task FK, not a commanded arm pose or a second camera solve."""
    task = adapter.task
    position = getattr(task, 'planning_object_position', None)
    quaternion = getattr(task, 'planning_object_quaternion', None)
    if position is None or quaternion is None:
        return None
    target = np.eye(4)
    target[:3, 3] = position
    target[:3, :3] = Rotation.from_quat(np.asarray(quaternion)[[1, 2, 3, 0]]).as_matrix()
    pelvis = adapter.data.body('pelvis')
    parent = np.eye(4)
    parent[:3, :3] = pelvis.xmat.reshape(3, 3)
    parent[:3, 3] = pelvis.xpos
    return np.linalg.inv(parent) @ target


class ObservePosePublisher:
    def __init__(self, node):
        from geometry_msgs.msg import PoseArray
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
        self.node = node
        self.publisher = node.create_publisher(PoseArray, TOPIC, QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE))
        self.clear()

    def send(self, matrix=None):
        from geometry_msgs.msg import Pose, PoseArray
        message = PoseArray()
        message.header.frame_id = 'pelvis'
        message.header.stamp = self.node.get_clock().now().to_msg()
        if matrix is not None:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, matrix[:3, 3])
            q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
            pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
            message.poses.append(pose)
        self.publisher.publish(message)

    def update(self, adapter):
        matrix = accepted_pose_in_pelvis(adapter)
        if matrix is not None:
            self.send(matrix)

    def clear(self):
        self.send()
