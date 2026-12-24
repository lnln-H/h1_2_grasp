"""Laptop-only map selection UI. PC3 owns all motion and watchdog decisions."""
import argparse
import json
import math
import secrets
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from std_msgs.msg import String

from realworld.localization.registration import read_xyz


PAGE = r'''<!doctype html><html lang="zh"><meta charset="utf-8"><title>直线导航</title>
<style>body{font:16px sans-serif;background:#17212b;color:white;margin:20px}canvas{background:#fff;max-width:100%;border:1px solid #888;cursor:crosshair}button{font-size:18px;padding:10px;margin:8px}#stop{background:#ba3030;color:white}</style>
<h2>直线导航</h2><p>在目标位置按住并拖动，红箭头指向机器人到达后的朝向；不检测障碍物。确认路径空旷。空格停止。</p>
<canvas id="map" width="1000" height="700"></canvas><p id="info">正在连接</p>
<button id="start">开始导航</button><button id="stop">停止导航（空格）</button>
<script>
const token=TOKEN, canvas=document.querySelector('#map'), ctx=canvas.getContext('2d');
let session=crypto.randomUUID(), points=[], bounds, goal=null, goalYaw=null, dragging=false, state={}, active=false, started=0;
function screen(x,y){let [xmin,xmax,ymin,ymax]=bounds; let s=Math.min(960/(xmax-xmin),660/(ymax-ymin));return [20+(x-xmin)*s,680-(y-ymin)*s]}
function world(x,y){let [xmin,xmax,ymin,ymax]=bounds; let s=Math.min(960/(xmax-xmin),660/(ymax-ymin));return [xmin+(x-20)/s,ymin+(680-y)/s]}
function draw(){if(!bounds)return;ctx.clearRect(0,0,1000,700);ctx.fillStyle='#666';for(let p of points){let [x,y]=screen(...p);ctx.fillRect(x,y,1,1)}
if(goal){let [x,y]=screen(...goal);ctx.fillStyle='red';ctx.strokeStyle='red';ctx.lineWidth=3;ctx.beginPath();ctx.arc(x,y,6,0,7);ctx.fill();if(goalYaw!==null){let dx=Math.cos(goalYaw),dy=-Math.sin(goalYaw),ex=x+32*dx,ey=y+32*dy;ctx.beginPath();ctx.moveTo(x,y);ctx.lineTo(ex,ey);ctx.lineTo(ex-9*dx-5*dy,ey-9*dy+5*dx);ctx.moveTo(ex,ey);ctx.lineTo(ex-9*dx+5*dy,ey-9*dy-5*dx);ctx.stroke()}}
if(state.pose){let [x,y]=screen(state.pose[0],state.pose[1]),a=state.pose[2];ctx.strokeStyle='blue';ctx.lineWidth=3;ctx.beginPath();ctx.arc(x,y,7,0,7);ctx.moveTo(x,y);ctx.lineTo(x+20*Math.cos(a),y-20*Math.sin(a));ctx.stroke()}}
function post(action,extra={}){return fetch('/control',{method:'POST',headers:{'Content-Type':'application/json','X-Token':token},body:JSON.stringify({action,session,...extra})})}
function point(e){let r=canvas.getBoundingClientRect();return [(e.clientX-r.left)*1000/r.width,(e.clientY-r.top)*700/r.height]}
canvas.onpointerdown=e=>{if(active||!bounds)return;let [x,y]=point(e);goal=world(x,y);goalYaw=null;dragging=true;canvas.setPointerCapture(e.pointerId);draw()};
canvas.onpointermove=e=>{if(!dragging||!goal)return;let [x,y]=point(e),[gx,gy]=screen(...goal),dx=x-gx,dy=gy-y;goalYaw=Math.hypot(dx,dy)>=8?Math.atan2(dy,dx):null;draw()};
canvas.onpointerup=e=>{if(!dragging)return;canvas.onpointermove(e);dragging=false};
canvas.onpointercancel=()=>{dragging=false;goalYaw=null;draw()};
document.querySelector('#start').onclick=()=>{if(active||!goal||goalYaw===null)return;session=crypto.randomUUID();active=true;started=Date.now();post('start_heading',{x:goal[0],y:goal[1],yaw:goalYaw}).catch(stop)};
function stop(){active=false;post('stop').catch(()=>{})}
document.querySelector('#stop').onclick=stop;window.addEventListener('keydown',e=>{if(e.code==='Space'){e.preventDefault();stop()}});
window.addEventListener('blur',stop);document.addEventListener('visibilitychange',()=>{if(document.hidden)stop()});
setInterval(()=>{if(active)post('heartbeat').catch(stop)},150);
setInterval(async()=>{try{state=await(await fetch('/state')).json();if(active&&Date.now()-started>1000&&(!state.status_fresh||!state.status||state.status.session!==session))stop();document.querySelector('#info').textContent=`定位: ${state.pose?'已接收，时间偏差 '+state.pose_age.toFixed(2)+' 秒（由 PC3 判定有效性）':'未接收'}；控制: ${state.status_fresh?JSON.stringify(state.status):'未连接 PC3'}；目标: ${goal?goal.map(x=>x.toFixed(2)).join(', '):'未选择'}；朝向: ${goalYaw===null?'请拖动箭头':(goalYaw*180/Math.PI).toFixed(1)+'°'}`;draw()}catch(e){stop()}},200);
fetch('/map').then(r=>r.json()).then(m=>{points=m.points;bounds=m.bounds;draw()});
</script></html>'''


class Viewer:
    def __init__(self, pcd):
        points = read_xyz(pcd)
        points = points[np.isfinite(points).all(axis=1)]
        if len(points) < 2:
            raise ValueError('Map has too few finite points')
        points = points[np.linspace(0, len(points) - 1, min(40000, len(points)), dtype=int), :2]
        lo, hi = points.min(axis=0) - 0.5, points.max(axis=0) + 0.5
        self.map = {'points': points.round(2).tolist(), 'bounds': [float(lo[0]), float(hi[0]), float(lo[1]), float(hi[1])]}
        self.pose, self.pose_at, self.status, self.status_at = None, 0., None, 0.
        self.token = secrets.token_urlsafe(24)
        self.node = rclpy.create_node('h1_navigation_laptop')
        self.pub = self.node.create_publisher(String, '/h1/navigation/control', 5)
        self.node.create_subscription(Odometry, '/h1/localization/odometry', self.on_pose, 5)
        self.node.create_subscription(String, '/h1/navigation/status', self.on_status, 5)

    def on_pose(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = [p.x, p.y, q.x, q.y, q.z, q.w]
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = self.node.get_clock().now().nanoseconds * 1e-9 - stamp
        norm = sum(v*v for v in values[2:])
        if msg.header.frame_id != 'map' or not all(math.isfinite(v) for v in values) or not .9 <= norm <= 1.1:
            self.pose = None
            return
        self.pose = [p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
        self.pose_at = time.monotonic() - age

    def on_status(self, msg):
        try:
            self.status = json.loads(msg.data)
            self.status_at = time.monotonic()
        except (ValueError, TypeError):
            pass

    def publish(self, data):
        msg = String()
        data['time'] = time.time()
        msg.data = json.dumps(data, allow_nan=False)
        self.pub.publish(msg)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--map', type=Path, required=True, help='local copy of GlobalMap.pcd')
    parser.add_argument('--port', type=int, default=9093)
    args = parser.parse_args()
    rclpy.init()
    viewer = Viewer(args.map)

    class Handler(BaseHTTPRequestHandler):
        def reply(self, body, content='application/json'):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(200); self.send_header('Content-Type', content); self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(data))); self.end_headers(); self.wfile.write(data)

        def do_GET(self):
            if self.path == '/':
                self.reply(PAGE.replace('TOKEN', json.dumps(viewer.token)), 'text/html; charset=utf-8')
            elif self.path == '/map':
                self.reply(json.dumps(viewer.map))
            elif self.path == '/state':
                self.reply(json.dumps({'pose': viewer.pose, 'pose_age': time.monotonic()-viewer.pose_at,
                                       'status': viewer.status, 'status_fresh': time.monotonic()-viewer.status_at < 1.}))
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path != '/control' or self.headers.get('X-Token') != viewer.token:
                self.send_error(403); return
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if length <= 0 or length > 1024: raise ValueError('bad length')
                data = json.loads(self.rfile.read(length))
                if data.get('action') not in ('start_heading', 'stop', 'heartbeat'): raise ValueError('bad action')
                viewer.publish(data)
                self.reply('{}')
            except (ValueError, TypeError, AttributeError):
                self.send_error(400)

        def log_message(self, *args):
            pass

    server = ThreadingHTTPServer(('127.0.0.1', args.port), Handler)
    thread = threading.Thread(target=rclpy.spin, args=(viewer.node,), daemon=True)
    thread.start()
    print(f'打开 http://127.0.0.1:{args.port} ，关闭或失焦将请求停止导航。', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close(); viewer.node.destroy_node(); rclpy.try_shutdown(); thread.join(timeout=2)


if __name__ == '__main__':
    main()
