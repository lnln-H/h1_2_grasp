"""Asynchronously initialise the existing FoundationPose/SAM2 services.

The candidate box is derived from aligned depth and gravity. The class never
publishes robot commands; the caller invokes tick only at an observation pose.
"""
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import time
import re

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
        self.rgb_received = self.depth_received = None
        self.generation = 0
        self.prompt_stamp = None
        self.observing = False
        self.max_age = float(cfg.get('vision_max_age_sec', 1.5))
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
        self.prompt_attempts = 0
        self.prompt_acknowledged = self.pose_missing_since = None

    def _rgb(self, msg):
        self.rgb, self.rgb_received = msg, time.monotonic()

    def _depth(self, msg):
        self.depth, self.depth_received = msg, time.monotonic()
    def _info(self, msg): self.info = msg

    def cancel(self):
        # Stop accepting local responses immediately. ROS cancellation does not
        # undo server work already running, so generations/timestamps still gate poses.
        self.generation += 1
        for field, client in (('add_future', self.add), ('prompt_future', self.prompt),
                              ('box_future', None)):
            future = getattr(self, field)
            setattr(self, field, None)
            setattr(self, field + '_generation', None)
            if future is not None:
                if client is not None:
                    client.remove_pending_request(future)
                future.cancel()
        self.started = None
        self.started_ros = None
        self.prompt_sent = None
        self.observing = False
        self.registered = self.prompted = False
        self.prompt_stamp = None
        self.pending_box = None
        self.box_source = None
        self.rgb = self.depth = self.info = None
        self.rgb_received = self.depth_received = None
        self.latest_attempt = self.last_log = float('-inf')
        self.prompt_attempts = 0
        self.prompt_acknowledged = self.pose_missing_since = None

    def begin(self):
        self.cancel()
        self.started = time.monotonic()
        self.started_ros = self.node.get_clock().now().nanoseconds*1e-9
        self.latest_attempt = float('-inf')
        self._log(f'[auto-prompt] begin generation={self.generation}', self.started)

    def _fresh(self, color, depth, received):
        now = self.node.get_clock().now().nanoseconds*1e-9
        offset = self.cfg.get('camera_stamp_offset_sec', 0.0)
        ages = [now-_stamp(msg)-offset for msg in (color, depth)]
        if min(ages) < -0.1 or max(ages) > self.max_age:
            return f'RGB-D age RGB={ages[0]:.3f}s depth={ages[1]:.3f}s; check camera clock or backlog'
        if received is None or time.monotonic()-received > self.max_age:
            return 'RGB-D reception has stopped'
        if min(_stamp(color), _stamp(depth))+offset < self.started_ros:
            return 'waiting for frames captured after observation settled'
        return None

    def _log(self, message, now, error=False):
        if now-self.last_log >= 5.0:
            if error:
                self.node.get_logger().warning(message)
            else:
                self.node.get_logger().info(message)
            self.last_log = now

    def tick(self, camera_up, tracker_has_target=False):
        if self.started is None:
            return
        now = time.monotonic()
        if not self.observing:
            self.observing = True
            self.started, self.started_ros = now, self.node.get_clock().now().nanoseconds*1e-9
            return
        # A live trusted track already exists. Age/frame errors must be fixed
        # at their source, not by repeatedly replacing the registered object.
        if tracker_has_target:
            self.pose_missing_since = None
            self.prompt_attempts = 1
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
                match = re.search(r'frame stamped (\d+)', result.message)
                if match is None:
                    raise RuntimeError('SAM2 response has no frame timestamp')
                stamp = int(match.group(1))*1e-9 + self.cfg.get('camera_stamp_offset_sec', 0.0)
                age = self.node.get_clock().now().nanoseconds*1e-9-stamp
                if stamp < self.started_ros or not -0.1 <= age <= self.max_age:
                    raise RuntimeError(f'SAM2 response frame is stale: age={age:.3f}s, '
                                       f'request_elapsed={now-self.prompt_sent:.3f}s')
                self.prompted, self.prompt_stamp = True, stamp
                # SAM2 completion is not FoundationPose registration completion.
                # Start the grace period here, not when the service was sent.
                self.prompt_acknowledged = self.pose_missing_since = now
                self.prompt_attempts += 1
                self.node.get_logger().info(f'[auto-prompt] SAM2 initialised: {result.message}; '
                    f'generation={self.generation}, request_elapsed={now-self.prompt_sent:.3f}s, frame_age={age:.3f}s')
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
                    self.pending_box = (box, self.box_source)
            except Exception as error:
                self._log(f'[auto-prompt] detection failed: {error}', now, True)
            self.box_future = None
        if self.prompted:
            if self.pose_missing_since is None:
                self.pose_missing_since = now
            wait = float(self.cfg.get('auto_prompt_initial_wait_sec', 30.0)
                         if self.prompt_attempts <= 1 else
                         self.cfg.get('auto_prompt_retry_wait_sec', 60.0))
            elapsed = now - self.pose_missing_since
            if elapsed < wait:
                self._log(f'[auto-prompt] waiting for FoundationPose; '
                          f'no_valid_pose={elapsed:.1f}/{wait:.1f}s, '
                          f'prompt_attempt={self.prompt_attempts}; keeping current prompt', now)
                return
            self._log(f'[auto-prompt] no valid pose for {elapsed:.1f}s; reacquiring once', now, True)
            self.prompted = False
            self.prompt_stamp = None
        if not self.registered:
            if now-self.latest_attempt < 2.0 or not self.add.service_is_ready(): return
            request = AddObject.Request()
            request.id = self.cfg['object_id']
            local_ids = {value.strip() for value in os.environ.get('H1_TRACKER_CONFIGURED_OBJECTS', '').split(',')}
            request.mesh_path = ('' if request.id in local_ids else
                                 self.cfg.get('tracker_mesh_path', self.cfg['auto_prompt_mesh']))
            request.mesh_scale = 1.0
            request.symmetry_json = ''
            self.add_future = self.add.call_async(request)
            self.add_future_generation = self.generation
            self.latest_attempt = now
            return
        if self.pending_box is not None:
            if not self.prompt.service_is_ready(): return
            box, (color, depth, received) = self.pending_box
            self.pending_box = None
            reason = self._fresh(color, depth, received)
            if reason:
                self._log(f'[auto-prompt] discarded detected box: {reason}', now, True)
                return
            request = Prompt.Request()
            request.id = self.cfg['object_id']
            request.box = [float(x) for x in box]
            self.prompt_future = self.prompt.call_async(request)
            self.prompt_future_generation = self.generation
            self.prompt_sent = now
            self.latest_attempt = now
            return
        if now-self.latest_attempt < 2.0 or self.rgb is None or self.depth is None or self.info is None:
            return
        color, depth, info = self.rgb, self.depth, self.info
        reason = self._fresh(color, depth, min(self.rgb_received, self.depth_received))
        if reason:
            self._log(f'[auto-prompt] {reason}', now, True)
            return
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
        self.box_source = (color, depth, min(self.rgb_received, self.depth_received))
        self.box_future_generation = self.generation
        self.box_future = self.pool.submit(paperbox_prompt_box, depth_array, matrix,
                                           np.asarray(camera_up, dtype=float).copy(),
                                           self.cfg['object_size_m'])
        self.latest_attempt = now

    def close(self):
        self.cancel()
        self.pool.shutdown(wait=False, cancel_futures=True)
