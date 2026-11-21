"""Subscribe to H1-2 measured LowState and publish one base-to-hand FK transform.

No robot command publisher or control service is created. LowState has no ROS
exposure clock: TF uses local receipt time, so collect only settled poses.
"""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

DEFAULT_URDF = Path(__file__).resolve().parents[1] / "src/h1_2_wbc/assets/h1_2/h1_2_with_FTP_hand.urdf"
# Same motor order as the existing H1-2 controller and visualization mapping.
MOTOR_INDEX = {"torso_joint": 12}
for side, start in (("left", 0), ("right", 6)):
    MOTOR_INDEX.update({f"{side}_{name}_joint": start + i for i, name in enumerate((
        "hip_yaw", "hip_pitch", "hip_roll", "knee", "ankle_pitch", "ankle_roll"))})
for side, start in (("left", 13), ("right", 20)):
    MOTOR_INDEX.update({f"{side}_{name}_joint": start + i for i, name in enumerate((
        "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
        "wrist_roll", "wrist_pitch", "wrist_yaw"))})


class HandChain:
    """Evaluate the URDF path between two links, including both branch directions."""

    def __init__(self, urdf, base, hand):
        root = ET.parse(urdf).getroot()
        links = {link.attrib["name"] for link in root.findall("link")}
        if base not in links or hand not in links or base == hand:
            raise ValueError("Choose distinct base/hand links present in the URDF")
        parents = {j.find("child").attrib["link"]: j for j in root.findall("joint")}
        def ancestors(link):
            result = [(link, None)]
            visited = {link}
            while link in parents:
                joint = parents[link]
                link = joint.find("parent").attrib["link"]
                if link in visited:
                    raise ValueError("URDF joint chain contains a cycle")
                visited.add(link)
                result.append((link, joint))
            return result

        base_path, hand_path = ancestors(base), ancestors(hand)
        hand_ancestors = {link: i for i, (link, _) in enumerate(hand_path)}
        common = next(((i, hand_ancestors[link]) for i, (link, _) in enumerate(base_path)
                       if link in hand_ancestors), None)
        if common is None:
            raise ValueError("Base and hand have no common ancestor in the URDF")
        base_count, hand_count = common
        path = [(joint, True) for _, joint in base_path[1:base_count + 1]]
        path += [(joint, False) for _, joint in reversed(hand_path[1:hand_count + 1])]
        self.joints = []
        for joint, inverse in path:
            name, kind = joint.attrib["name"], joint.attrib["type"]
            if kind not in ("fixed", "revolute", "continuous"):
                raise ValueError(f"Unsupported joint type: {name}: {kind}")
            if kind != "fixed" and name not in MOTOR_INDEX:
                raise ValueError(f"No verified H1-2 motor mapping for {name}")
            origin = joint.find("origin")
            attributes = origin.attrib if origin is not None else {}
            pose = np.eye(4)
            pose[:3, 3] = np.fromstring(attributes.get("xyz", "0 0 0"), sep=" ")
            pose[:3, :3] = Rotation.from_euler(
                "xyz", np.fromstring(attributes.get("rpy", "0 0 0"), sep=" ")).as_matrix()
            axis_node = joint.find("axis")
            axis = np.fromstring(axis_node.attrib["xyz"] if axis_node is not None else "1 0 0", sep=" ")
            if kind != "fixed":
                norm = np.linalg.norm(axis)
                if not np.isfinite(norm) or norm == 0:
                    raise ValueError(f"Invalid axis for {name}")
                axis = axis / norm
            self.joints.append((name, kind, pose, axis, inverse))

    def evaluate(self, motor_positions):
        result = np.eye(4)
        for name, kind, origin, axis, inverse in self.joints:
            motion = np.eye(4)
            if kind != "fixed":
                index = MOTOR_INDEX[name]
                if index >= len(motor_positions) or not np.isfinite(motor_positions[index]):
                    raise ValueError(f"Missing/nonfinite motor feedback: {name} (index {index})")
                motion[:3, :3] = Rotation.from_rotvec(axis * motor_positions[index]).as_matrix()
            step = origin @ motion
            result = result @ (np.linalg.inv(step) if inverse else step)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--state-topic", default="/lowstate")
    parser.add_argument("--base-frame", default="right_ankle_roll_link")
    parser.add_argument("--hand-frame", default="right_base_link")
    args, ros_args = parser.parse_known_args()
    try:
        chain = HandChain(args.urdf, args.base_frame, args.hand_frame)
    except (ValueError, OSError, ET.ParseError) as error:
        parser.error(str(error))

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from tf2_ros import TransformBroadcaster
    from unitree_hg.msg import LowState

    class RobotTF(Node):
        def __init__(self):
            super().__init__("hand_eye_measured_fk")
            self.broadcaster = TransformBroadcaster(self)
            self.subscription = self.create_subscription(
                LowState, args.state_topic, self.receive, qos_profile_sensor_data)
            self.seen = False

        def receive(self, message):
            stamp = self.get_clock().now().to_msg()
            try:
                pose = chain.evaluate([motor.q for motor in message.motor_state])
            except ValueError as error:
                self.get_logger().error(str(error), throttle_duration_sec=2)
                return
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = args.base_frame
            tf.child_frame_id = args.hand_frame
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = map(float, pose[:3, 3])
            q = Rotation.from_matrix(pose[:3, :3]).as_quat()
            tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w = map(float, q)
            self.broadcaster.sendTransform(tf)
            if not self.seen:
                self.get_logger().info("Measured FK received; TF uses local receipt time. Record settled poses only.")
                self.seen = True

    rclpy.init(args=ros_args)
    node = RobotTF()
    node.get_logger().info(f"Waiting for {args.state_topic}; publishing {args.base_frame} -> {args.hand_frame}")
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
