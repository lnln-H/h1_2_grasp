"""PC3 observation request; boxes and segmentation stay on PC5."""
import json
import math
import time
import uuid
from std_msgs.msg import String


class RemotePrompt:
    def __init__(self, node, cfg, on_invalidated=None):
        self.node, self.cfg, self.on_invalidated = node, cfg, on_invalidated
        self.publisher = node.create_publisher(String, '/h1_grasp/manual_request', 10)
        self.subscription = node.create_subscription(String, '/h1_grasp/fp_box_status', self.on_status, 10)
        self.token = None
        self.armed = False
        self.last_publish = 0.
        self.last_status = 0.
        self.add_future = self.prompt_future = self.reset_future = None
        self.reuse_after_registration = False
        self.cancel()

    def _invalidate(self):
        if self.prompted and self.on_invalidated:
            self.on_invalidated()
        self.registered = self.prompted = False
        self.prompt_stamp = None

    def cancel(self):
        self._invalidate() if hasattr(self, 'prompted') else None
        self.token = None
        self.armed = False
        self.registered = self.prompted = False
        self.prompt_stamp = None
        self.box_status = '等待观察请求'
        self._publish()

    def begin(self):
        self.cancel()
        self.token = uuid.uuid4().hex
        self.box_status = '等待 PC5 注册和分割'

    def close(self):
        self.cancel()

    def _publish(self):
        msg = String()
        msg.data = json.dumps(dict(token=self.token if self.armed else None, object_id=self.cfg['object_id'],
                                   image_topic=self.cfg['auto_prompt_image_topic']))
        self.publisher.publish(msg)
        self.last_publish = time.monotonic()

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
            if (not self.token or not self.armed or data['token'] != self.token or data['object_id'] != self.cfg['object_id']
                    or data['image_topic'] != self.cfg['auto_prompt_image_topic']):
                return
            ready, prompted = data['ready'] is True, data['prompted'] is True
            stamp = data.get('prompt_stamp')
            if prompted and (not ready or not isinstance(stamp, (float, int)) or not math.isfinite(stamp)):
                return
            if not prompted:
                self._invalidate()
            self.registered, self.prompted = ready, prompted
            self.prompt_stamp = float(stamp) if prompted else None
            self.box_status = str(data.get('status', ''))
            self.last_status = time.monotonic()
        except (KeyError, ValueError, TypeError):
            return

    def tick(self, camera_up=None, tracker_has_target=False):
        now = time.monotonic()
        if self.token and not self.armed:
            self.armed = True
            self._publish()
        if self.prompted and now - self.last_status > 1.5:
            self._invalidate()
            self.box_status = 'PC5 状态过期'
        if now - self.last_publish >= .5:
            self._publish()
