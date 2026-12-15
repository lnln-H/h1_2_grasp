#!/usr/bin/env python3
"""PC5-owned box prompting, registration and persisted successful boxes."""
import json
import math
import os
from pathlib import Path
import tempfile
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from pose_tracker_msgs.srv import AddObject, Prompt


def valid_box(box, width, height):
    if not isinstance(box, list) or len(box) != 4 or width <= 0 or height <= 0:
        return False
    try:
        x0, y0, x1, y1 = [float(v) for v in box]
        return (all(math.isfinite(v) for v in (x0, y0, x1, y1)) and
                0 <= x0 < x1 < width and 0 <= y0 < y1 < height)
    except (TypeError, ValueError):
        return False


class BoxCoordinator(Node):
    def __init__(self):
        super().__init__('fp_box_coordinator')
        self.camera = self.declare_parameter('camera', 'right').value
        if self.camera not in ('head', 'right'):
            raise ValueError('Unsupported camera')
        self.image_topic = f'/camera/{self.camera}/color/image_raw'
        self.cache_dir = Path(self.declare_parameter('cache_dir', str(Path.home() / '.h1_grasp_boxes')).value)
        self.publisher = self.create_publisher(String, '/h1_grasp/fp_box_status', 10)
        self.create_subscription(String, '/h1_grasp/manual_request', self.on_request, 10)
        self.create_subscription(String, '/h1_grasp/manual_box', self.on_box, 10)
        self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        self.add = self.create_client(AddObject, '/pose_tracker/pose_tracker/add_object')
        self.prompt = self.create_client(Prompt, '/pose_tracker/segmenter/prompt')
        self.token = self.object_id = None
        self.generation = 0
        self.last_request = 0.
        self.image_size = None
        self.image_received = 0.
        self.registered = self.prompted = False
        self.prompt_stamp = None
        self.box = None
        self.box_image_size = None
        self.cache_attempted = False
        self.inflight = None
        self.retry_at = 0.
        self.status = '等待 PC3 观察请求'
        self.create_timer(.2, self.tick)

    def path(self):
        import hashlib
        key = hashlib.sha256((self.object_id + '\0' + self.image_topic).encode()).hexdigest()
        return self.cache_dir / (key + '.json')

    def read_box(self):
        try:
            data = json.loads(self.path().read_text())
            if (data['object_id'] == self.object_id and data['image_topic'] == self.image_topic
                    and tuple(data['image_size']) == self.image_size
                    and valid_box(data['box'], *self.image_size)):
                return data['box']
        except (OSError, KeyError, TypeError, ValueError):
            pass
        return None

    def save_box(self, box):
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        path = self.path()
        tmp = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=path.parent, delete=False) as stream:
                tmp = stream.name
                json.dump(dict(object_id=self.object_id, image_topic=self.image_topic,
                               image_size=self.image_size, box=box), stream)
            os.replace(tmp, path)
        finally:
            if tmp and os.path.exists(tmp):
                os.unlink(tmp)

    def publish(self):
        msg = String()
        msg.data = json.dumps(dict(token=self.token, object_id=self.object_id, image_topic=self.image_topic,
                                   ready=bool(self.token and self.registered), prompted=self.prompted,
                                   prompt_stamp=self.prompt_stamp, status=self.status))
        self.publisher.publish(msg)

    def on_image(self, msg):
        self.image_size = (int(msg.width), int(msg.height))
        self.image_received = time.monotonic()

    def on_request(self, msg):
        try:
            data = json.loads(msg.data)
            token = data['token']
            if token is not None and (not isinstance(token, str) or not token or
                    not isinstance(data['object_id'], str) or not data['object_id'] or
                    data['image_topic'] != self.image_topic):
                return
            if token != self.token:
                self.generation += 1
                self.token = token
                self.object_id = data.get('object_id') if token else None
                self.registered = self.prompted = False
                self.prompt_stamp = None
                self.box = None
                self.box_image_size = None
                self.cache_attempted = False
                self.retry_at = 0.
                self.status = '等待物体注册和新图像' if token else '等待 PC3 观察请求'
                self.publish()
            elif token and data['object_id'] != self.object_id:
                return
            self.last_request = time.monotonic()
        except (ValueError, KeyError, TypeError):
            return

    def on_box(self, msg):
        try:
            data = json.loads(msg.data)
            if (not self.token or data['token'] != self.token or data['image_topic'] != self.image_topic
                    or not self.registered or self.image_size is None
                    or time.monotonic() - self.image_received > 2.
                    or tuple(data['image_size']) != self.image_size
                    or not valid_box(data['box'], *self.image_size)):
                return
            self.generation += 1
            self.box = data['box']
            self.box_image_size = self.image_size
            self.prompted = False
            self.prompt_stamp = None
            self.status = '收到新框，等待分割确认'
            self.publish()
        except (ValueError, KeyError, TypeError):
            return

    def tick(self):
        now = time.monotonic()
        if self.token and now - self.last_request > 2.:
            self.generation += 1
            self.token = None
            self.registered = self.prompted = False
            self.prompt_stamp = None
            self.status = 'PC3 观察请求已失效'
        self.publish()
        if self.inflight:
            kind, future, generation, sent, box = self.inflight
            if not future.done():
                return
            self.inflight = None
            try:
                result = future.result()
                if not result.success:
                    raise RuntimeError(result.message)
                if generation != self.generation:
                    return
                if kind == 'add':
                    self.registered = True
                    self.status = '已注册；等待相机或框选'
                else:
                    self.save_box(box)
                    self.prompted = True
                    self.prompt_stamp = sent
                    self.status = '框选成功，等待新位姿'
                self.publish()
            except Exception as error:
                self.status = f'{kind} 失败：{error}'
                self.get_logger().warning(self.status)
                self.retry_at = now + 2.
                if kind == 'prompt' and generation == self.generation:
                    self.box = None
                self.publish()
            return
        if not self.token or now < self.retry_at:
            return
        if not self.registered and self.add.service_is_ready():
            req = AddObject.Request(); req.id = self.object_id; req.mesh_path = ''; req.mesh_scale = 1.
            self.inflight = ('add', self.add.call_async(req), self.generation, None, None)
        elif self.registered and not self.prompted and self.image_size and now - self.image_received <= 2.:
            if self.box is not None and self.box_image_size != self.image_size:
                self.box = None
                self.status = '图像尺寸已变化，请重新框选'
                self.cache_attempted = True
            box = self.box if self.box is not None else (None if self.cache_attempted else self.read_box())
            if box is None:
                self.status = '请在 Laptop 框选目标'
            elif self.prompt.service_is_ready():
                self.cache_attempted = True
                req = Prompt.Request(); req.id = self.object_id; req.box = [float(x) for x in box]
                self.box = None
                stamp = self.get_clock().now().nanoseconds * 1e-9
                self.inflight = ('prompt', self.prompt.call_async(req), self.generation, stamp, box)
                self.status = '正在对当前图像应用框选'


def main():
    rclpy.init()
    node = BoxCoordinator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
