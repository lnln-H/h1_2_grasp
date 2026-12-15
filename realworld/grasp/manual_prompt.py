"""Coordinate an operator box with one current PC3 observation request."""
import json
import os
from pathlib import Path
import tempfile
import time
import uuid

from std_msgs.msg import String
from pose_tracker_msgs.srv import AddObject, Prompt, RemoveObject


class ManualPrompt:
    def __init__(self, node, cfg):
        self.node, self.cfg = node, cfg
        self.add = node.create_client(AddObject, '/pose_tracker/pose_tracker/add_object')
        self.prompt = node.create_client(Prompt, '/pose_tracker/segmenter/prompt')
        self.reset_track = node.create_client(RemoveObject, '/pose_tracker/segmenter/reset_track')
        self.reset_track_first = node.create_client(RemoveObject, '/pose_tracker/segmenter/reset_track_first')
        self.publisher = node.create_publisher(String, '/h1_grasp/manual_request', 10)
        self.subscription = node.create_subscription(String, '/h1_grasp/manual_box', self.on_box, 10)
        self.generation = 0
        self.add_future = self.prompt_future = self.reset_future = None
        self.started = None
        self.last_publish = 0.0
        self.retry_at = 0.0
        self.cached_prompt = self._load_cached_prompt()
        self.cache_restored = self.cached_prompt is not None
        self.reuse_after_registration = False
        self.segmentation_reset_done = False
        self.last_tracker_check = 0.0
        self.cancel()

    def _cache_path(self):
        tuning = self.cfg.get('tuning_file')
        return Path(tuning).parent / '.manual_prompt_cache.json' if tuning else None

    def _load_cached_prompt(self):
        path = self._cache_path()
        if path is None:
            return None
        try:
            data = json.loads(path.read_text())
            if (data['object_id'] != self.cfg['object_id']
                    or data['image_topic'] != self.cfg.get('auto_prompt_image_topic', '/camera/right/color/image_raw')
                    or data['object_asset'] != self.cfg.get('object_asset')):
                return None
            identity = tuple(tuple(bytes.fromhex(item) for item in group) for group in data['tracker_identity'])
            if len(identity) != 2 or not all(identity):
                return None
            return {'object_id': data['object_id'], 'tracker_identity': identity}
        except (OSError, ValueError, KeyError, TypeError):
            return None

    def _store_cached_prompt(self):
        path = self._cache_path()
        if path is None or self.cached_prompt is None:
            return
        data = {'object_id': self.cfg['object_id'], 'object_asset': self.cfg.get('object_asset'),
                'image_topic': self.cfg.get('auto_prompt_image_topic', '/camera/right/color/image_raw'),
                'tracker_identity': [[gid.hex() for gid in group]
                                     for group in self.cached_prompt['tracker_identity']]}
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent,
                                             prefix='.manual_prompt_cache.', delete=False) as stream:
                temporary = stream.name
                json.dump(data, stream)
            os.replace(temporary, path)
        except OSError as error:
            self.node.get_logger().warning(f'[manual prompt] Cannot persist prompt identity: {error}')
        finally:
            if temporary and os.path.exists(temporary):
                os.unlink(temporary)

    def _forget_cached_prompt(self):
        self.cached_prompt = None
        self.cache_restored = False
        path = self._cache_path()
        if path is not None:
            try:
                path.unlink(missing_ok=True)
            except OSError as error:
                self.node.get_logger().warning(f'[manual prompt] Cannot remove prompt identity: {error}')

    def _invalidate_disk_cache_before_reset(self):
        """A process restart must not reuse a possibly unfinished remote reset."""
        path = self._cache_path()
        if path is None:
            return True
        try:
            path.unlink(missing_ok=True)
            return True
        except OSError as error:
            self.box_status = f'无法清除复用缓存，禁止重置：{error}'
            self.node.get_logger().warning(f'[manual prompt] {self.box_status}')
            return False

    def _tracker_identity(self):
        """Identify the pose publisher so a restarted tracker cannot reuse old prompts."""
        pose = self.node.get_publishers_info_by_topic(self.cfg['pose_topic'])
        masks = self.node.get_publishers_info_by_topic('/pose_tracker/object_masks')
        return (tuple(sorted(bytes(info.endpoint_gid) for info in pose)),
                tuple(sorted(bytes(info.endpoint_gid) for info in masks))) if pose and masks else None

    def cancel(self):
        self.generation += 1
        self.token = None
        self.started = None
        self.registered = self.prompted = False
        self.prompt_stamp = None
        self.box = None
        self.reuse_after_registration = False
        self.segmentation_reset_done = False
        self.box_status = '等待本轮框选'
        self._publish()

    def begin(self):
        self.cancel()
        self.token = uuid.uuid4().hex
        self.started = time.monotonic()
        self.retry_at = 0.0
        identity = self._tracker_identity()
        if (self.cached_prompt is not None and identity
                and self.cached_prompt['object_id'] == self.cfg['object_id']
                and self.cached_prompt['tracker_identity'] == identity):
            self.reuse_after_registration = True
            self.box_status = '等待重置SAM2分割跟踪'
        elif self.cached_prompt is not None and identity:
            self._forget_cached_prompt()
        self.last_tracker_check = self.started
        self._publish()

    def close(self):
        self.cancel()

    def _publish(self):
        msg = String()
        msg.data = json.dumps({'token': self.token, 'ready': bool(self.token and self.registered),
                               'prompted': bool(self.token and self.prompted),
                               'image_topic': self.cfg.get('auto_prompt_image_topic', '/camera/right/color/image_raw')})
        self.publisher.publish(msg)
        self.last_publish = time.monotonic()

    def on_box(self, msg):
        try:
            value = json.loads(msg.data)
            box = value['box']
            if self.cfg.get('observation_camera') == 'head' and value.get('image_topic') != self.cfg['auto_prompt_image_topic']:
                self.box_status = '框选图像话题与头部相机不一致'
                return
            if not self.token or value['token'] != self.token:
                self.box_status = '已收到框，但请求标识不是当前轮次'
                return
            if not self.registered or self.prompt_future is not None:
                self.box_status = '已收到框，但当前注册/提示状态不接受新框'
                return
            if not isinstance(box, list) or len(box) != 4:
                self.box_status = '已收到框，但坐标格式无效'
                return
            import math
            box = [float(v) for v in box]
            if not all(math.isfinite(v) and v >= 0 for v in box) or box[2] <= box[0] or box[3] <= box[1]:
                self.box_status = '已收到框，但坐标无效'
                return
            if not self._invalidate_disk_cache_before_reset():
                return
            self.box = box
            # An explicit new box replaces the previous prompt only after the
            # service responds; do not use the old track during replacement.
            self.prompted = False
            self.prompt_stamp = None
            self._forget_cached_prompt()
            self.box_status = '已收到当前轮次框选，等待提交识别服务'
        except (ValueError, TypeError, KeyError):
            self.box_status = '已收到框，但消息格式无效'
            return

    def tick(self, camera_up=None, tracker_has_target=False):
        if self.started is None:
            return
        now = time.monotonic()
        if self.cached_prompt is not None and not self.reuse_after_registration and not self.registered:
            identity = self._tracker_identity()
            if identity is None:
                self.box_status = '等待识别端身份以恢复框选'
                if now - self.last_publish >= 0.5:
                    self._publish()
                return
            if identity == self.cached_prompt['tracker_identity']:
                self.reuse_after_registration = True
            else:
                self._forget_cached_prompt()
        if self.cached_prompt is not None and now - self.last_tracker_check >= 1.0:
            self.last_tracker_check = now
            identity = self._tracker_identity()
            if (not identity or identity != self.cached_prompt['tracker_identity']
                    or not self.add.service_is_ready() or not self.prompt.service_is_ready()):
                self._forget_cached_prompt()
                self.reuse_after_registration = False
                self.registered = self.prompted = False
                self.prompt_stamp = None
                self.box_status = '识别端已变化或不可用，需要重新框选'
                self._publish()
        if time.monotonic() - self.last_publish >= 0.5:
            self._publish()
        # Do not overlap generations: an old service may still mutate PC5.
        for name in ('reset_future', 'add_future', 'prompt_future'):
            future = getattr(self, name)
            if future is None:
                continue
            if not future.done():
                return
            generation = getattr(self, name + '_generation')
            setattr(self, name, None)
            try:
                response = future.result()
                if not response.success:
                    raise RuntimeError(response.message)
                if generation == self.generation:
                    if name == 'reset_future':
                        self.segmentation_reset_done = True
                        if self.cfg.get('foundationpose_observe_mode', 'restart') == 'continuous':
                            identity = self._tracker_identity()
                            if self.cached_prompt is not None and identity == self.cached_prompt['tracker_identity']:
                                self.registered = self.prompted = True
                                self.prompt_stamp = self.node.get_clock().now().nanoseconds * 1e-9
                                self.box_status = 'SAM2已重置到首个框选帧，沿用位姿跟踪并等待新位姿'
                                self._store_cached_prompt()
                            else:
                                self._forget_cached_prompt()
                                self.box_status = '识别端已变化，需要重新框选'
                            self.reuse_after_registration = False
                        else:
                            self.box_status = 'SAM2中间记忆已清除，等待位姿估计重新初始化'
                    elif name == 'add_future':
                        self.registered = True
                        if self.reuse_after_registration:
                            identity = self._tracker_identity()
                            if (self.cached_prompt is not None and identity
                                    and identity == self.cached_prompt['tracker_identity']):
                                self.prompted = True
                                # Require images captured after the reinitialization response.
                                self.prompt_stamp = self.node.get_clock().now().nanoseconds * 1e-9
                                self.box_status = '位姿估计已重新初始化，复用分割并等待新位姿'
                                self._store_cached_prompt()
                            else:
                                self._forget_cached_prompt()
                                self.box_status = '识别端已变化，需要重新框选'
                            self.reuse_after_registration = False
                    else:
                        self.prompted = True
                        self.prompt_stamp = self.sent_stamp
                        self.box_status = '识别端已确认本轮框选'
                        identity = self._tracker_identity()
                        self.cached_prompt = ({'object_id': self.cfg['object_id'],
                                               'tracker_identity': identity, 'stamp': self.sent_stamp}
                                              if identity else None)
                        self.cache_restored = False
                        self._store_cached_prompt()
                    self._publish()
            except Exception as error:
                self.node.get_logger().warning(f'[manual prompt] {name} failed: {error}')
                self.retry_at = time.monotonic() + 2.0
                if name == 'reset_future':
                    if self.cache_restored:
                        self._forget_cached_prompt()
                        self.reuse_after_registration = False
                        self.box_status = f'无法恢复框选，请重新框选：{error}'
                    else:
                        self.box_status = f'SAM2记忆重置失败：{error}'
                elif name == 'prompt_future':
                    self.box = None
                    self.box_status = f'本轮框选服务失败：{error}'
            if generation != self.generation:
                self.registered = self.prompted = False
            return
        if self.reuse_after_registration and not self.segmentation_reset_done:
            reset_client = (self.reset_track_first if self.cfg.get('foundationpose_observe_mode', 'restart') == 'continuous'
                            else self.reset_track)
            if time.monotonic() >= self.retry_at and reset_client.service_is_ready():
                if not self._invalidate_disk_cache_before_reset():
                    self.retry_at = now + 2.0
                    return
                request = RemoveObject.Request()
                request.id = self.cfg['object_id']
                self.reset_future = reset_client.call_async(request)
                self.reset_future_generation = self.generation
                self.box_status = '等待识别端清除SAM2中间记忆'
            else:
                self.box_status = '等待SAM2记忆重置服务或重试'
        elif not self.registered and time.monotonic() >= self.retry_at and self.add.service_is_ready():
            request = AddObject.Request()
            request.id = self.cfg['object_id']
            request.mesh_path = ''  # PC5 resolves the ID using its own configuration.
            request.mesh_scale = 1.0
            self.add_future = self.add.call_async(request)
            self.add_future_generation = self.generation
        elif self.registered and not self.prompted and self.box is not None and self.prompt.service_is_ready():
            request = Prompt.Request()
            request.id, request.box = self.cfg['object_id'], self.box
            self.box = None
            self.sent_stamp = self.node.get_clock().now().nanoseconds * 1e-9
            self.prompt_future = self.prompt.call_async(request)
            self.prompt_future_generation = self.generation
            self.box_status = '已提交本轮框选，等待识别端响应'
