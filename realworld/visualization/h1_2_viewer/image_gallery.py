"""Local image selection page; ROS image subscriptions exist only while selected."""
from __future__ import annotations

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
import json
from threading import Lock, Thread, Event
import time
from urllib.parse import urlparse, parse_qs

import numpy as np
from PIL import Image as PILImage

from .head_camera_ros import decode_rgb, decode_depth

SESSION_TIMEOUT = 8.0


def image_topics(profile):
    head, hands = profile.settings['head_camera'], profile.settings['hand_cameras']
    choices = {
        'head_rgb': ('头部彩色', head['rgb_topic'], 'rgb'),
        'head_depth': ('头部深度', head['depth_topic'], 'depth'),
        'left_rgb': ('左手彩色', hands['left']['rgb_topic'], 'rgb'),
        'left_depth': ('左手深度', hands['left']['depth_topic'], 'depth'),
        'right_rgb': ('右手彩色', hands['right']['rgb_topic'], 'rgb'),
        'right_depth': ('右手深度', hands['right']['depth_topic'], 'depth'),
        'foundation_box': ('FoundationPose 框选结果', '/pose_tracker/segmenter/boxed_image', 'rgb'),
        'lidar': ('雷达点云', profile.settings['source']['lidar_topic'], 'lidar'),
    }
    return {key: value for key, value in choices.items() if value[1]}


class ImageSubscriptions:
    def __init__(self, node, choices, image_type=None, qos=None, clock=time.monotonic, head_info_topic=None,
                 head_colorize_depth=False, head_rgbd_tolerance_ms=0.0):
        if image_type is None:
            from sensor_msgs.msg import Image
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            image_type, qos = Image, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node, self.choices, self.image_type, self.qos, self.clock = node, choices, image_type, qos, clock
        self.lock = Lock()
        self.sessions = {}
        self.subscriptions = {}
        self.generations = {}
        self.head_info_topic = head_info_topic
        self.head_info_subscription = None
        from .hand_depth import HandDepthSubscriptions
        self.hand_depth = HandDepthSubscriptions(node, choices, qos)
        from .rgbd import RgbdPairer
        self.head_sync = RgbdPairer(head_rgbd_tolerance_ms) if head_colorize_depth else None
        if head_colorize_depth and not all(key in choices for key in ('head_rgb', 'head_depth')):
            raise ValueError('Colored head depth needs configured RGB and depth topics')
        self.frames = {}
        self.closed = False

    def update(self, client, keys):
        if not isinstance(client, str) or not client or len(client) > 128:
            raise ValueError('invalid client')
        if not isinstance(keys, list) or any(not isinstance(k, str) or k not in self.choices for k in keys):
            raise ValueError('invalid image choice')
        with self.lock:
            if self.closed:
                return
            if keys:
                self.sessions[client] = (set(keys), self.clock())
            else:
                self.sessions.pop(client, None)
            self._sync()

    def expire(self):
        with self.lock:
            now = self.clock()
            self.sessions = {k: v for k, v in self.sessions.items() if now-v[1] < SESSION_TIMEOUT}
            self._sync()

    def _sync(self):
        wanted = set().union(*(v[0] for v in self.sessions.values())) if self.sessions else set()
        # RGB is a dependency of the colored 3D cloud, even if its 2D card is
        # unchecked. It is released when neither it nor depth is selected.
        if self.head_sync is not None and 'head_depth' in wanted:
            wanted.add('head_rgb')
        wanted.update(self.hand_depth.dependencies(wanted))
        for side in ('left', 'right'):
            if side + '_depth' in wanted:
                self.hand_depth.enable(side)
            elif side in self.hand_depth.active:
                self.hand_depth.disable(side)
        for key in set(self.subscriptions) - wanted:
            sub = self.subscriptions.pop(key)
            self.generations.pop(key, None)
            self.frames.pop(key, None)
            self.node.destroy_subscription(sub)
            if key == 'lidar':
                with self.node.data_lock:
                    self.node.pending.pop('lidar', None)
                    self.node.pending['gallery_lidar_closed'] = True
            if key == 'head_depth' and self.head_info_subscription is not None:
                self.node.destroy_subscription(self.head_info_subscription)
                self.head_info_subscription = None
                with self.node.data_lock:
                    self.node.head_info = self.node.head_pending = None
                    self.node.head_pair = None
                    if self.head_sync is not None:
                        from .rgbd import RgbdPairer
                        self.head_sync = RgbdPairer(self.head_sync.tolerance_ns / 1_000_000)
                    self.node.pending['gallery_head_depth_closed'] = True
        for key in wanted - set(self.subscriptions):
            generation = object()
            self.generations[key] = generation
            def receive(msg, key=key, generation=generation):
                with self.lock:
                    if self.generations.get(key) is generation:
                        if key == 'lidar':
                            with self.node.data_lock:
                                self.node.pending.pop('gallery_lidar_closed', None)
                                self.node.pending['lidar'] = msg
                            return
                        self.frames[key] = (msg, self.clock())
                        self.hand_depth.receive(key, msg)
                        if key in ('head_depth', 'head_rgb') and self.head_info_topic:
                            with self.node.data_lock:
                                if self.head_sync is not None and 'head_depth' in self.generations:
                                    matched = self.head_sync.add('depth' if key == 'head_depth' else 'rgb', msg)
                                    if matched is not None:
                                        self.node.head_pair = matched
                                elif key == 'head_depth':
                                    self.node.head_pending = msg
            topic = self.choices[key][1]
            msg_type = self.image_type
            if key == 'lidar':
                from sensor_msgs.msg import PointCloud2
                msg_type = PointCloud2
            self.subscriptions[key] = self.node.create_subscription(msg_type, topic, receive, self.qos)
            if key == 'head_depth' and self.head_info_topic:
                from sensor_msgs.msg import CameraInfo
                def receive_info(msg, generation=generation):
                    with self.lock:
                        if self.generations.get('head_depth') is generation:
                            with self.node.data_lock:
                                self.node.head_info = msg
                self.head_info_subscription = self.node.create_subscription(CameraInfo, self.head_info_topic, receive_info, self.qos)

    def frame(self, key):
        with self.lock:
            entry = self.frames.get(key)
            return entry[0] if entry is not None and self.clock() - entry[1] < 3.0 else None

    def close(self):
        with self.lock:
            self.closed = True
            self.sessions.clear()
            self._sync()


def jpeg(msg, kind):
    if kind == 'depth':
        depth = decode_depth(msg)
        # Fixed 0–3 m scale; invalid values remain black.
        pixels = np.zeros(depth.shape, dtype=np.uint8)
        valid = np.isfinite(depth) & (depth > 0)
        pixels[valid] = np.clip((1.0 - depth[valid] / 3.0) * 255, 1, 255).astype(np.uint8)
        image = PILImage.fromarray(pixels, mode='L')
    else:
        image = PILImage.fromarray(decode_rgb(msg))
    out = BytesIO()
    image.save(out, format='JPEG', quality=75)
    return out.getvalue()


HTML = '''<!doctype html><html lang="zh"><meta charset="utf-8"><title>H1-2 图像选择</title>
<style>body{font:15px system-ui;background:#141922;color:#e8edf5;margin:20px} label{display:inline-block;margin:8px 16px 8px 0} .grid{display:flex;flex-wrap:wrap;gap:12px}.card{background:#242b37;padding:8px} img{width:min(640px,45vw);height:auto;background:#000} small{color:#a9b8ca}</style>
<h2>传感器选择</h2><p>勾选后订阅对应话题；取消勾选或关闭此页即取消本页订阅。<button onclick="loadChoices()">刷新话题</button></p>
<div id="choices"></div><div class="grid" id="images"></div><p><small>深度为 0–3 米灰度预览；框选图为分割结果包围框，不代表抓取成功。</small></p>
<script>
const client=crypto.randomUUID(), enabled=new Set(), cards=new Map(); let choices={};
function send(){return fetch('/api/select',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({client,keys:[...enabled]})}).catch(()=>{});}
function loadChoices(){fetch('/api/choices').then(r=>r.json()).then(data=>{for(const [key,item] of Object.entries(data)){if(choices[key])continue;choices[key]=item;let l=document.createElement('label'),c=document.createElement('input');c.type='checkbox';c.onchange=()=>{if(c.checked){enabled.add(key);if(item.kind!=='lidar'){let card=document.createElement('div'),title=document.createElement('div'),img=document.createElement('img');card.className='card';title.textContent=item.label+' · '+item.topic;card.append(title,img);document.querySelector('#images').append(card);cards.set(key,{card,img});}}else{enabled.delete(key);cards.get(key)?.card.remove();cards.delete(key);}send();};l.append(c,document.createTextNode(' '+item.label));document.querySelector('#choices').append(l);}});}loadChoices();
setInterval(()=>{if(enabled.size)send();},1000);
setInterval(()=>{for(const [key,item] of cards)item.img.src='/api/frame?key='+encodeURIComponent(key)+'&client='+encodeURIComponent(client)+'&t='+Date.now();},500);
window.addEventListener('pagehide',()=>{navigator.sendBeacon('/api/select',new Blob([JSON.stringify({client,keys:[]})],{type:'application/json'}));});
</script></html>'''


class Gallery:
    def __init__(self, node, profile, port=9091):
        self.choices = image_topics(profile)
        self.manager = ImageSubscriptions(node, self.choices,
            head_info_topic=profile.settings['head_camera'].get('info_topic'),
            head_colorize_depth=profile.settings['head_camera']['colorize_depth'],
            head_rgbd_tolerance_ms=profile.settings['head_camera']['rgbd_tolerance_ms'])
        manager, choices = self.manager, self.choices
        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args): pass
            def reply(self, code, data, content):
                self.send_response(code); self.send_header('Content-Type', content)
                self.send_header('Cache-Control', 'no-store'); self.send_header('Content-Length', str(len(data)))
                self.end_headers(); self.wfile.write(data)
            def do_GET(self):
                url = urlparse(self.path)
                if url.path == '/':
                    return self.reply(200, HTML.encode(), 'text/html; charset=utf-8')
                if url.path == '/api/choices':
                    if hasattr(manager.node, 'get_topic_names_and_types'):
                        discovered = manager.node.get_topic_names_and_types()
                        with manager.lock:
                            known = {value[1] for value in choices.values()}
                            for topic, types in discovered:
                                if 'sensor_msgs/msg/Image' in types and topic not in known:
                                    choices['ros:' + topic] = (topic, topic, 'depth' if 'depth' in topic.lower() else 'rgb')
                                    known.add(topic)
                    with manager.lock:
                        data = {k: {'label': v[0], 'topic': v[1], 'kind': v[2]} for k,v in choices.items()}
                    return self.reply(200, json.dumps(data).encode(), 'application/json')
                if url.path == '/api/frame':
                    q = parse_qs(url.query); key = q.get('key', [''])[0]; client = q.get('client', [''])[0]
                    with manager.lock:
                        allowed = client in manager.sessions and key in manager.sessions[client][0]
                    msg = manager.frame(key) if allowed else None
                    if msg is None:
                        return self.reply(404, b'waiting for image', 'text/plain')
                    try:
                        return self.reply(200, jpeg(msg, choices[key][2]), 'image/jpeg')
                    except (ValueError, TypeError, BufferError, KeyError):
                        return self.reply(422, b'invalid image', 'text/plain')
                self.reply(404, b'not found', 'text/plain')
            def do_POST(self):
                if self.path != '/api/select':
                    return self.reply(404, b'not found', 'text/plain')
                try:
                    length = int(self.headers.get('Content-Length', '0'))
                    if not 0 < length <= 4096: raise ValueError('invalid length')
                    data = json.loads(self.rfile.read(length))
                    manager.update(data['client'], data['keys'])
                except (ValueError, KeyError, TypeError, json.JSONDecodeError):
                    return self.reply(400, b'invalid request', 'text/plain')
                self.reply(200, b'ok', 'text/plain')
        self.server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
        self.stop = Event()
        self.server_thread = Thread(target=self.server.serve_forever, daemon=True, name='image-gallery-http')
        self.expirer = Thread(target=self._expire, daemon=True, name='image-gallery-expiry')
        self.server_thread.start(); self.expirer.start()

    def _expire(self):
        while not self.stop.wait(1.0): self.manager.expire()

    def close(self):
        self.stop.set()
        self.server.shutdown(); self.server.server_close()
        self.server_thread.join(timeout=2); self.expirer.join(timeout=2)
        self.manager.close()
