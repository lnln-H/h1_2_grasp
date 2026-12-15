"""Show the current ROS image and submit an operator-drawn SAM2 box."""
from __future__ import annotations

import json
import time
import tkinter as tk

import rclpy
from PIL import Image as PILImage, ImageTk
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from pose_tracker_ros.images import to_rgb


class ManualBoxPrompt(Node):
    def __init__(self):
        super().__init__('manual_box_prompt')
        initial_topic = str(self.declare_parameter('image_topic', '/camera/head/color/image_raw').value)
        self.image_topic = ''
        self.request_token = None
        self.box_publisher = self.create_publisher(String, '/h1_grasp/manual_box', 10)
        self.request_subscription = self.create_subscription(String, '/h1_grasp/fp_box_status', self.on_request, 10)
        self.subscription = None
        self.rgb = None
        self.image_received_at = None
        self.registered = False
        self.prompt_future = None
        self.anchor = None
        self.selected = None
        self.photo = None
        self.root = tk.Tk()
        self.root.title('FoundationPose - 框选抓取物体')
        self.status = tk.StringVar(value='等待 PC3 观察请求以选择相机...')
        tk.Label(self.root, text='用鼠标左键拖框，框住目标后点击“确认框选”；R 重选。').pack()
        self.canvas = tk.Canvas(self.root, width=640, height=480, bg='black', cursor='crosshair')
        self.canvas.pack()
        self.image_item = self.canvas.create_image(0, 0, anchor='nw')
        self.rectangle = self.canvas.create_rectangle(0, 0, 0, 0, outline='#00ff00', width=2, state='hidden')
        self.canvas.bind('<ButtonPress-1>', self.drag_start)
        self.canvas.bind('<B1-Motion>', self.drag_move)
        self.canvas.bind('<ButtonRelease-1>', self.drag_end)
        self.root.bind('<r>', lambda _event: self.clear_box())
        tk.Button(self.root, text='确认框选', command=self.submit).pack()
        tk.Label(self.root, textvariable=self.status, wraplength=640).pack()
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.running = True
        if initial_topic:
            self.switch_image_topic(initial_topic)
        self.root.after(20, self.tick)

    def switch_image_topic(self, topic):
        if topic == self.image_topic:
            return
        if self.subscription is not None:
            self.destroy_subscription(self.subscription)
        self.image_topic = topic
        self.rgb = None
        self.image_received_at = None
        self.photo = None
        self.registered = False
        self.clear_box()
        self.canvas.itemconfigure(self.image_item, image='')
        self.subscription = self.create_subscription(
            Image, topic, lambda msg: self.on_image(msg, topic), qos_profile_sensor_data)
        self.root.title(f'FoundationPose - 框选抓取物体 [{topic}]')
        self.status.set(f'已选择 {topic}，等待相机画面。')

    def on_request(self, msg):
        try:
            request = json.loads(msg.data)
            token, ready = request['token'], request['ready']
            topic = request.get('image_topic', '/camera/right/color/image_raw')
            if topic not in ('/camera/right/color/image_raw', '/camera/head/color/image_raw'):
                self.registered = False
                self.status.set('观察请求中的相机话题不受支持。')
                return
            self.switch_image_topic(topic)
            if token != self.request_token:
                self.request_token = token
                self.clear_box()
            self.registered = bool(token and ready)
            if self.registered and self.selected is None:
                self.status.set(request.get('status') or ('已识别目标；需要更换目标时可重新框选。'
                                if request.get('prompted', False) else '识别请求已就绪，请框选目标。'))
            elif not self.registered and self.selected is None:
                self.status.set('等待新的识别请求。')
        except (ValueError, KeyError, TypeError):
            return

    def on_image(self, msg, topic):
        # Freeze the displayed image while dragging/selecting. SAM2 always uses
        # the newest image at service time, so the object must stay still.
        if topic != self.image_topic or self.anchor is not None or self.selected is not None:
            return
        try:
            self.rgb = to_rgb(msg)
            self.image_received_at = time.monotonic()
        except (ValueError, TypeError) as error:
            self.get_logger().warning(f'Camera image invalid: {error}', throttle_duration_sec=5.0)

    def drag_start(self, event):
        if self.rgb is None or self.prompt_future is not None:
            return
        self.anchor = (event.x, event.y)
        self.selected = None
        self.canvas.itemconfigure(self.rectangle, state='normal')
        self.drag_move(event)

    def drag_move(self, event):
        if self.anchor is not None:
            self.canvas.coords(self.rectangle, *self.anchor, event.x, event.y)

    def drag_end(self, event):
        if self.anchor is None or self.rgb is None:
            return
        h, w = self.rgb.shape[:2]
        x0, y0 = self.anchor
        self.anchor = None
        x0, x1 = sorted((max(0, min(w - 1, x0)), max(0, min(w - 1, event.x))))
        y0, y1 = sorted((max(0, min(h - 1, y0)), max(0, min(h - 1, event.y))))
        if x1 - x0 < 4 or y1 - y0 < 4:
            self.clear_box()
            self.status.set('框太小，请重新拖框。')
            return
        self.selected = [float(x0), float(y0), float(x1), float(y1)]
        self.canvas.coords(self.rectangle, x0, y0, x1, y1)
        self.status.set('请保持物体和相机静止，然后点击“确认框选”。')

    def clear_box(self):
        self.anchor = self.selected = None
        self.canvas.itemconfigure(self.rectangle, state='hidden')
        self.status.set('请重新拖框。')

    def submit(self):
        if self.selected is None:
            self.status.set('请先在图像上拖框。')
            return
        if not self.registered:
            self.status.set('识别服务尚未准备好，请稍候。')
            return
        if self.image_received_at is None or time.monotonic() - self.image_received_at > 5.0:
            self.clear_box()
            self.status.set('所选图像已超过 5 秒，请重新拖框。')
            return
        message = String()
        height, width = self.rgb.shape[:2]
        message.data = json.dumps({'token': self.request_token, 'box': self.selected,
                                   'image_topic': self.image_topic, 'image_size': [width, height]})
        self.box_publisher.publish(message)
        self.registered = False
        self.status.set('框选已提交，等待识别结果。')

    def tick(self):
        if not self.running:
            return
        try:
            for _ in range(5):
                rclpy.spin_once(self, timeout_sec=0.0)
            if self.rgb is not None and self.anchor is None and self.selected is None:
                height, width = self.rgb.shape[:2]
                self.canvas.config(width=width, height=height)
                self.photo = ImageTk.PhotoImage(PILImage.fromarray(self.rgb))
                self.canvas.itemconfigure(self.image_item, image=self.photo)
            self.root.after(30, self.tick)
        except Exception as error:
            self.get_logger().error(f'Manual prompt UI error: {error}')
            self.close()

    def close(self):
        self.running = False
        self.root.destroy()


def main():
    rclpy.init()
    node = None
    try:
        node = ManualBoxPrompt()
        node.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
