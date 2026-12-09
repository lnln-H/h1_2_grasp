"""ROS 2 bridge between Newton's wrist RGB-D camera and pose-tracker-ros2.

The simulator deliberately keeps ROS optional.  Importing this module is safe in
the normal ``uv`` environment; the ROS imports occur only when the bridge is
enabled.  Run the simulator in an environment which has the pose-tracker ROS
packages sourced before enabling it.
"""

from __future__ import annotations

from collections import OrderedDict
from dataclasses import dataclass
import time

import numpy as np

# Re-export these helpers here for existing callers of pose_tracker.
from h1_2_wbc.perception.pose_geometry import (quaternion_wxyz, rotation_from_xyzw,
                            upright_cuboid_pose, world_from_camera_pose, world_from_optical_pose)


@dataclass(frozen=True)
class CameraPose:
    """World pose of the ROS optical frame at image capture time."""
    position: np.ndarray
    rotation: np.ndarray


class PoseTrackerBridge:
    """Publish Newton RGB-D and expose trusted FoundationPose estimates in world coordinates."""

    def __init__(self, settings, wrist_vision, *, record_frames=False):
        try:
            import rclpy
            from rclpy.node import Node
            from sensor_msgs.msg import CameraInfo, Image
            from pose_tracker_msgs.msg import TrackedObjectArray
            from pose_tracker_msgs.srv import AddObject, Prompt, RemoveObject, GetObjectPose
        except ImportError as error:  # Keep ordinary simulator installs ROS-free.
            raise RuntimeError(
                "FoundationPose bridge needs ROS 2 Humble plus pose_tracker_msgs. "
                "Source scripts/activate_newton_ros.sh to load the simulation environment and "
                "pose_tracker_ros2's installed interfaces before enabling perception.pose_tracker."
            ) from error

        self._rclpy, self._Image, self._CameraInfo = rclpy, Image, CameraInfo
        self._AddObject, self._Prompt, self._RemoveObject = AddObject, Prompt, RemoveObject
        self._GetObjectPose, self._TrackedObjectArray = GetObjectPose, TrackedObjectArray
        self.settings, self.wrist_vision = settings, wrist_vision
        self.config = settings.pose_tracker
        rclpy.init(args=None)
        self.node = Node("newton_pose_tracker_bridge")
        self.image_pub = self.node.create_publisher(Image, self.config.image_topic, 30)
        self.depth_pub = self.node.create_publisher(Image, self.config.depth_topic, 30)
        self.info_pub = self.node.create_publisher(CameraInfo, self.config.camera_info_topic, 1)
        self.add_client = self.node.create_client(AddObject, "/pose_tracker/pose_tracker/add_object")
        self.prompt_client = self.node.create_client(Prompt, "/pose_tracker/segmenter/prompt")
        self.reset_client = self.node.create_client(RemoveObject, "/pose_tracker/tracker_services/reset")
        self.pose_client = self.node.create_client(GetObjectPose, "/pose_tracker/tracker_services/get_object_pose")
        self._pose_future = None
        self._camera_poses: OrderedDict[tuple[int, int], CameraPose] = OrderedDict()
        self._record_frames = bool(record_frames)
        self._diagnostic_frames = OrderedDict()
        self._latest = None
        self._added = self._prompted = False
        self._add_future = self._prompt_future = None
        self._pending_box = None
        self._remove_futures = []
        self._reset_in_progress = False
        self._tilt_rejected_stamps = set()
        self._tilt_reacquisitions = 0
        self._last_publish_s = float("-inf")
        self._mujoco_camera_id = None
        if bool(getattr(self.config, "use_mujoco_camera_pose", False)):
            self._mujoco_camera_id = self.wrist_vision.model.camera("wrist_camera").id

    def close(self):
        deadline = time.monotonic() + 15.0
        while self._reset_in_progress and time.monotonic() < deadline:
            self._rclpy.spin_once(self.node, timeout_sec=0.05)
            self._advance_reset()
        if self._reset_in_progress:
            self.node.get_logger().error('FoundationPose reset did not complete before shutdown')
        self.node.destroy_node()
        self._rclpy.try_shutdown()

    def reset(self, *, reacquire=False):
        """Start a clean episode on both remote tracker nodes.

        The tracker reset service asynchronously clears both tracker and SAM2
        state. Registration and prompting wait for its reply so a new episode
        cannot race with the previous one. Repeated calls while it is in flight
        are idempotent.
        """
        self._added = self._prompted = False
        self._pending_box = None
        self._latest = None
        self._camera_poses.clear()
        self._diagnostic_frames.clear()
        self._pose_future = None
        self._tilt_rejected_stamps.clear()
        if not reacquire:
            self._tilt_reacquisitions = 0
        if self._reset_in_progress:
            return
        self._reset_in_progress = True
        self._remove_futures = []
        self._advance_reset()

    def publish(self, rgb, depth, *, diagnostic_truth=None):
        """Publish one registered RGB-D frame and retain its camera pose by stamp."""
        self._rclpy.spin_once(self.node, timeout_sec=0.0)
        period_s = 1.0 / max(float(self.config.publish_rate_hz), 0.1)
        if time.monotonic() - self._last_publish_s < period_s:
            return
        self._last_publish_s = time.monotonic()
        stamp = self.node.get_clock().now().to_msg()
        key = (int(stamp.sec), int(stamp.nanosec))
        position, rotation = self._camera_pose()
        self._camera_poses[key] = CameraPose(np.asarray(position, float).copy(), np.asarray(rotation, float).copy())
        if self._record_frames:
            self._diagnostic_frames[key] = (np.asarray(rgb).copy(), np.asarray(depth, dtype=np.float32).copy(), diagnostic_truth)
            while len(self._diagnostic_frames) > 30:
                self._diagnostic_frames.popitem(last=False)
        while len(self._camera_poses) > 180:
            self._camera_poses.popitem(last=False)
        self.image_pub.publish(self._image(rgb, "rgb8", stamp))
        self.depth_pub.publish(self._image(np.asarray(depth, dtype=np.float32), "32FC1", stamp))
        self.info_pub.publish(self._camera_info(stamp))
        if self.config.auto_register:
            self._ensure_object(rgb, depth)

    def _camera_pose(self):
        """World optical pose from hand FK and the measured optical extrinsic."""
        vision = self.wrist_vision
        optical = getattr(self.settings, "hand_eye_optical", None)
        if self._mujoco_camera_id is None and optical is not None:
            hand = vision.data.body(optical.reference_body)
            hand_rotation = hand.xmat.reshape(3, 3)
            w, x, y, z = optical.quaternion_wxyz
            return (
                hand.xpos + hand_rotation @ np.asarray(optical.translation, dtype=float),
                hand_rotation @ rotation_from_xyzw([x, y, z, w]),
            )
        # Legacy configs and the explicit simulation diagnostic override use
        # MuJoCo camera axes. Convert once before storing the optical pose.
        if self._mujoco_camera_id is None:
            position, rotation = vision.camera_pose()
        else:
            position = np.asarray(vision.data.cam_xpos[self._mujoco_camera_id], dtype=float)
            rotation = np.asarray(vision.data.cam_xmat[self._mujoco_camera_id], dtype=float).reshape(3, 3)
        return position, rotation @ np.diag([1.0, -1.0, -1.0])

    def latest_observation(self):
        """Return the newest trusted object pose in the existing WristVision result shape."""
        self._rclpy.spin_once(self.node, timeout_sec=0.0)
        if self._pose_future is not None and self._pose_future.done():
            try:
                response = self._pose_future.result()
                if response.success:
                    self._on_poses(self._TrackedObjectArray(header=response.header, objects=[response.object]))
            except Exception as error:
                self.node.get_logger().warn(f'Pose service failed: {error}')
            self._pose_future = None
        if self._prompted and self._pose_future is None and self.pose_client.service_is_ready():
            request = self._GetObjectPose.Request()
            request.id = self.config.object_id
            self._pose_future = self.pose_client.call_async(request)
        return self._latest

    def _image(self, array, encoding, stamp):
        array = np.ascontiguousarray(array)
        message = self._Image()
        message.header.stamp, message.header.frame_id = stamp, self.config.frame_id
        message.height, message.width = array.shape[:2]
        message.encoding, message.is_bigendian = encoding, False
        message.step, message.data = array.strides[0], array.tobytes()
        return message

    def _camera_info(self, stamp):
        camera = self.settings.camera
        message = self._CameraInfo()
        message.header.stamp, message.header.frame_id = stamp, self.config.frame_id
        message.width, message.height = int(camera.width), int(camera.height)
        message.k = [camera.fx, 0.0, camera.cx, 0.0, camera.fy, camera.cy, 0.0, 0.0, 1.0]
        message.p = [camera.fx, 0.0, camera.cx, 0.0, 0.0, camera.fy, camera.cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        message.distortion_model, message.d = "plumb_bob", [0.0] * 5
        return message

    def _on_poses(self, message):
        # Do not accept a delayed pose from a preceding episode while the
        # reset service is still clearing SAM2/FoundationPose state.
        if not self._prompted:
            return
        key = (int(message.header.stamp.sec), int(message.header.stamp.nanosec))
        camera_pose = self._camera_poses.get(key)
        if camera_pose is None:
            return  # A stale result cannot safely be transformed using a new wrist pose.
        for tracked in message.objects:
            if tracked.id != self.config.object_id or tracked.trust != tracked.TRUST_OK:
                continue
            pose = tracked.pose.pose
            position, quaternion = world_from_optical_pose(
                camera_pose.position,
                camera_pose.rotation,
                [pose.position.x, pose.position.y, pose.position.z],
                [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
            )
            if bool(getattr(self.config, "upright_symmetric_cuboid", False)):
                quaternion = upright_cuboid_pose(quaternion)
                w, x, y, z = quaternion
                tilt = np.degrees(np.arccos(np.clip(1.0 - 2.0 * (x*x + y*y), -1.0, 1.0)))
                if (bool(getattr(self.config, "reject_non_upright", False))
                        and tilt > float(getattr(self.config, "upright_max_tilt_deg", 30.0))):
                    self._latest = None
                    self._tilt_rejected_stamps.add(key)
                    self.node.get_logger().warning(
                        f'FoundationPose rejected: cuboid tilt {tilt:.1f} deg exceeds upright limit',
                        throttle_duration_sec=5.0,
                    )
                    if len(self._tilt_rejected_stamps) >= 3 and self._tilt_reacquisitions < 2:
                        self._tilt_reacquisitions += 1
                        self.node.get_logger().warning(
                            f'Reacquiring object after invalid poses ({self._tilt_reacquisitions}/2)'
                        )
                        self.reset(reacquire=True)
                    return
                self._tilt_rejected_stamps.clear()
            w, x, y, z = quaternion
            yaw = float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))
            self._latest = {
                "position": position,
                "quaternion": quaternion,
                "yaw_rad": yaw,
                "trust": "ok",
                "state": tracked.state,
                "decision": tracked.decision,
                "score": float(tracked.score),
                "visible": float(tracked.visible),
                "source": "foundationpose",
                "stamp_sec": key[0],
                "stamp_nanosec": key[1],
                "position_optical": [pose.position.x, pose.position.y, pose.position.z],
                "orientation_optical_xyzw": [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w],
            }
            return

    def save_diagnostic(self, directory, observation):
        """Save the RGB-D pair and camera transform matching a returned pose."""
        import json
        from pathlib import Path
        import cv2

        key = (observation['stamp_sec'], observation['stamp_nanosec'])
        frames, camera = self._diagnostic_frames.get(key), self._camera_poses.get(key)
        if frames is None or camera is None:
            self.node.get_logger().warning('Diagnostic RGB-D frame was evicted before pose arrived')
            return False
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        rgb, depth, truth = frames
        if not cv2.imwrite(str(directory / 'rgb.png'), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
            raise RuntimeError(f'Cannot save diagnostic RGB in {directory}')
        np.save(directory / 'depth_m.npy', depth, allow_pickle=False)
        # Draw the estimated 3-D model box, projected using the same optical
        # pose, intrinsics, and image stamp. The model extents are diagnostic
        # only; simulation truth is never fed into the pose estimate.
        half = np.asarray(self.wrist_vision.model.geom('object_geom').size, dtype=float)
        vertices = np.array([[x, y, z] for x in (-half[0], half[0])
                             for y in (-half[1], half[1]) for z in (-half[2], half[2])])
        rotation = rotation_from_xyzw(observation['orientation_optical_xyzw'])
        points = vertices @ rotation.T + np.asarray(observation['position_optical'])
        canvas = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if np.all(points[:, 2] > 1e-6):
            intrinsics = self.settings.camera
            pixels = np.column_stack((intrinsics.fx * points[:, 0] / points[:, 2] + intrinsics.cx,
                                      intrinsics.fy * points[:, 1] / points[:, 2] + intrinsics.cy))
            pixels = np.rint(pixels).astype(int)
            for i in range(8):
                for bit in (1, 2, 4):
                    j = i ^ bit
                    if i < j:
                        cv2.line(canvas, tuple(pixels[i]), tuple(pixels[j]), (0, 255, 255), 2)
        if not cv2.imwrite(str(directory / 'pose_overlay.png'), canvas):
            raise RuntimeError(f'Cannot save diagnostic overlay in {directory}')
        metadata = {k: v.tolist() if isinstance(v, np.ndarray) else v for k, v in observation.items()}
        metadata['model_size_m'] = (2 * half).tolist()
        metadata['camera_intrinsics'] = {k: float(getattr(self.settings.camera, k)) for k in ('fx', 'fy', 'cx', 'cy')}
        metadata['camera_world_position'] = camera.position.tolist()
        metadata['camera_world_rotation'] = camera.rotation.tolist()
        metadata['camera_world_rotation_basis'] = 'ros_optical'
        metadata['simulation_truth_at_capture'] = truth
        (directory / 'pose.json').write_text(json.dumps(metadata, indent=2))
        return True

    def _ensure_object(self, rgb, depth):
        """Register the mesh and teach SAM2 once from the legacy colour mask.

        The HSV mask supplies only a user-equivalent initial prompt.  It never
        supplies the 3-D pose consumed by the controller.
        """
        if not self._advance_reset():
            return
        if self._add_future is not None and self._add_future.done():
            response = self._add_future.result()
            if response.success:
                self._added = True
            else:
                self.node.get_logger().error(f"Cannot register FoundationPose object: {response.message}")
            self._add_future = None
        if self._prompt_future is not None and self._prompt_future.done():
            response = self._prompt_future.result()
            if response.success:
                self._prompted = True
            else:
                self.node.get_logger().error(f"Cannot send SAM2 prompt: {response.message}")
            self._prompt_future = None

        if not self._added and self._add_future is None and self.add_client.service_is_ready():
            request = self._AddObject.Request()
            request.id = self.config.object_id
            from pathlib import Path
            mesh_path = Path(self.config.mesh_path)
            if not mesh_path.is_absolute():
                mesh_path = (Path.cwd() / mesh_path).resolve()
            request.mesh_path = str(mesh_path)
            request.mesh_scale = float(self.config.mesh_scale)
            request.symmetry_json = self.config.symmetry_json
            self._add_future = self.add_client.call_async(request)
            return

        if self._added and not self._prompted and self._prompt_future is None:
            if self._pending_box is None:
                box = self.wrist_vision.object_prompt_box(rgb, depth)
                if box is None:
                    self.node.get_logger().warning(
                        'SAM2 initial prompt waiting: no object-colour component passed the '
                        'HSV/depth/area filters; check the wrist RGB-D and perception.object settings',
                        throttle_duration_sec=5.0,
                    )
                    return
                self._pending_box = [float(value) for value in box]
                self.node.get_logger().info(f'SAM2 initial prompt box: {self._pending_box}')
            if self.prompt_client.service_is_ready():
                request = self._Prompt.Request()
                request.id = self.config.object_id
                request.box = self._pending_box
                self._prompt_future = self.prompt_client.call_async(request)

    def _advance_reset(self):
        # A request already delivered to a remote node cannot be cancelled by
        # dropping its local future. Let it finish before removing the object,
        # otherwise a delayed AddObject or Prompt can recreate old state.
        if self._reset_in_progress:
            pending = [f for f in (self._add_future, self._prompt_future) if f is not None]
            if any(not f.done() for f in pending):
                return False
            self._add_future = self._prompt_future = None
        if self._reset_in_progress and not self._remove_futures:
            if not self.reset_client.service_is_ready():
                return False
            request = self._RemoveObject.Request()
            request.id = self.config.object_id
            self._remove_futures = [self.reset_client.call_async(request)]
        if self._remove_futures:
            if not all(future.done() for future in self._remove_futures):
                return False
            # Wait for successful cleanup before allowing re-registration.
            for future in self._remove_futures:
                try:
                    response = future.result()
                    if not response.success:
                        self.node.get_logger().warn(f"Tracker cleanup failed: {response.message}")
                        self._remove_futures = []
                        return False
                except Exception as error:  # noqa: BLE001 - service exceptions must not leave reset stuck
                    self.node.get_logger().warn(f"Tracker cleanup service failed: {error}")
                    self._remove_futures = []
                    return False
            self._remove_futures = []
            self._reset_in_progress = False
        return not self._reset_in_progress
