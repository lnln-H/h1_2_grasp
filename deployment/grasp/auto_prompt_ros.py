"""Asynchronously initialise the existing FoundationPose/SAM2 services.

The candidate box is derived from aligned depth and gravity. The class never
publishes robot commands; the caller invokes tick only at an observation pose.
"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import time

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from pose_tracker_msgs.srv import AddObject, Prompt

from auto_prompt_geometry import paperbox_prompt_box


def _stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def _depth_metres(msg):
    if msg.encoding == '16UC1':
        dtype = np.dtype('>u2' if msg.is_bigendian else '<u2')
        scale = 0.001
    elif msg.encoding == '32FC1':
        dtype = np.dtype('>f4' if msg.is_bigendian else '<f4')
        scale = 1.0
    else:
        raise ValueError(f'Unsupported aligned depth encoding: {msg.encoding}')
    row_size = msg.width*dtype.itemsize
    if msg.step < row_size or len(msg.data) < msg.step*msg.height:
        raise ValueError('Aligned depth image has an invalid row stride or buffer size')
    raw = np.frombuffer(msg.data, dtype=np.uint8, count=msg.height*msg.step).reshape(msg.height, msg.step)
    return raw[:, :row_size].copy().view(dtype).reshape(msg.height, msg.width).astype(np.float32)*scale


class AutomaticPrompt:
    """Register a mesh and send a single box; retry only while observing."""
    def __init__(self, node, cfg):
        self.node, self.cfg = node, cfg
        self.rgb = self.depth = self.info = None
        self._subs = [
            node.create_subscription(Image, cfg['auto_prompt_image_topic'], self._rgb, qos_profile_sensor_data),
            node.create_subscription(Image, cfg['auto_prompt_depth_topic'], self._depth, qos_profile_sensor_data),
            node.create_subscription(CameraInfo, cfg['auto_prompt_info_topic'], self._info, qos_profile_sensor_data),
        ]
        self.add = node.create_client(AddObject, '/pose_tracker/pose_tracker/add_object')
        self.prompt = node.create_client(Prompt, '/pose_tracker/segmenter/prompt')
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='auto-prompt')
        self.add_future = self.prompt_future = self.box_future = None
        self.started = None
        self.latest_attempt = float('-inf')
        self.last_log = float('-inf')
        self.registered = self.prompted = False
        self.pending_box = None

    def _rgb(self, msg): self.rgb = msg
    def _depth(self, msg): self.depth = msg
    def _info(self, msg): self.info = msg

    def begin(self):
        # Calls already dispatched to services must complete before another
        # request can be sent; keep their futures across cancelled attempts.
        self.started = time.monotonic()
        self.started_ros = self.node.get_clock().now().nanoseconds*1e-9
        self.registered = self.prompted = False
        self.pending_box = None

    def _log(self, message, now, error=False):
        if now-self.last_log >= 5.0:
            if error:
                self.node.get_logger().warning(message)
            else:
                self.node.get_logger().info(message)
            self.last_log = now

    def tick(self, camera_up, tracker_has_target=False):
        if self.started is None:
            self.begin()
        now = time.monotonic()
        # A live trusted track already exists. Age/frame errors must be fixed
        # at their source, not by repeatedly replacing the registered object.
        if tracker_has_target:
            return
        # Let an already tracking instance deliver its next pose first.
        if now-self.started < 1.0:
            return
        if self.add_future is not None:
            if not self.add_future.done(): return
            try:
                result = self.add_future.result()
                if not result.success: raise RuntimeError(result.message)
                self.registered = True
                self._log(f'[auto-prompt] model {self.cfg["object_id"]} loaded', now)
            except Exception as error:
                self._log(f'[auto-prompt] model registration failed: {error}', now, True)
            self.add_future = None
        if self.prompt_future is not None:
            if not self.prompt_future.done(): return
            try:
                result = self.prompt_future.result()
                if not result.success: raise RuntimeError(result.message)
                self.prompted = True
                self._log(f'[auto-prompt] SAM2 initialised: {result.message}', now)
            except Exception as error:
                self._log(f'[auto-prompt] prompt failed: {error}', now, True)
            self.prompt_future = None
        if self.box_future is not None:
            if not self.box_future.done(): return
            try:
                box, reason = self.box_future.result()
                if box is None:
                    self._log(f'[auto-prompt] waiting: {reason}', now, True)
                else:
                    self.pending_box = box
            except Exception as error:
                self._log(f'[auto-prompt] detection failed: {error}', now, True)
            self.box_future = None
        if self.prompted:
            # Reacquire only if the caller continues waiting without a valid
            # pose, and only after giving registration/tracking time to finish.
            if now-self.latest_attempt < 5.0: return
            self.prompted = False
        if not self.registered:
            if now-self.latest_attempt < 2.0 or not self.add.service_is_ready(): return
            request = AddObject.Request()
            request.id = self.cfg['object_id']
            request.mesh_path = str(Path(self.cfg['auto_prompt_mesh']).resolve())
            request.mesh_scale = 1.0
            request.symmetry_json = ''
            self.add_future = self.add.call_async(request)
            self.latest_attempt = now
            return
        if self.pending_box is not None:
            if not self.prompt.service_is_ready(): return
            request = Prompt.Request()
            request.id = self.cfg['object_id']
            request.box = [float(x) for x in self.pending_box]
            self.pending_box = None
            self.prompt_future = self.prompt.call_async(request)
            self.latest_attempt = now
            return
        if now-self.latest_attempt < 2.0 or self.rgb is None or self.depth is None or self.info is None:
            return
        color, depth, info = self.rgb, self.depth, self.info
        offset = self.cfg.get('camera_stamp_offset_sec', 0.0)
        if (color.header.frame_id != self.cfg['hand_eye']['camera_frame']
                or depth.header.frame_id != self.cfg['hand_eye']['camera_frame']
                or color.width != depth.width or color.height != depth.height
                or abs(_stamp(color)-_stamp(depth)) > 0.08
                or min(_stamp(color), _stamp(depth))+offset < self.started_ros):
            self._log('[auto-prompt] waiting for matching post-observation RGB-D frames', now, True)
            return
        if info.width != color.width or info.height != color.height:
            self._log('[auto-prompt] camera info size differs from RGB-D frames', now, True)
            return
        try:
            depth_array = _depth_metres(depth)
            matrix = np.asarray(info.k, dtype=float).reshape(3, 3)
        except (ValueError, TypeError) as error:
            self._log(f'[auto-prompt] invalid camera data: {error}', now, True)
            return
        self.box_future = self.pool.submit(paperbox_prompt_box, depth_array, matrix,
                                           np.asarray(camera_up, dtype=float).copy(),
                                           self.cfg['object_size_m'])
        self.latest_attempt = now

    def close(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
