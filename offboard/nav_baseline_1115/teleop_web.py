#!/usr/bin/env python3
"""Browser teleop for TRACE mapping.

Serves a single page on http://localhost:8899 and republishes button presses as
Twist on /trace/cmd_requested (the only topic the velocity gate consumes).
The gate, collision monitor and laser stop remain the enforcement layer: this
server clamps speed and emits a zero command if no fresh instruction arrives
within 0.5 s, so a closed tab or a dropped Wi-Fi link stops the robot.
"""
import json
import math
import os
import pathlib
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

PORT = int(os.environ.get('TRACE_TELEOP_PORT', '8899'))
VMAX = 0.09
WMAX = 0.30
DEADMAN = 0.5

PAGE = """<!doctype html>
<html lang="zh"><head><meta charset="utf-8">
<title>TRACE 遥控建图</title>
<style>
 body{font-family:-apple-system,"Segoe UI",sans-serif;background:#12151a;color:#e6e9ef;
      display:flex;flex-direction:column;align-items:center;margin:0;padding:18px;user-select:none}
 h1{font-size:16px;font-weight:600;margin:0 0 4px}
 .hint{font-size:12px;color:#8b93a1;margin-bottom:14px}
 .pad{display:grid;grid-template-columns:repeat(3,88px);grid-template-rows:repeat(3,88px);gap:8px}
 button{background:#1e242e;color:#e6e9ef;border:1px solid #2f3745;border-radius:12px;
        font-size:22px;cursor:pointer;transition:.08s;touch-action:none}
 button:active,button.on{background:#2d6cf6;border-color:#5b90ff;transform:scale(.96)}
 button:disabled{opacity:.25;cursor:not-allowed}
 .sp{visibility:hidden}
 .row{display:flex;gap:10px;align-items:center;margin-top:16px;font-size:13px}
 input[type=range]{width:180px}
 .stat{margin-top:14px;font-size:12px;color:#8b93a1;line-height:1.7;font-family:ui-monospace,monospace}
 .v{color:#5ad48b}
 .bad{color:#ff6b6b}
 .ready{font-size:13px;margin-top:10px;padding:6px 12px;border-radius:8px;background:#1b2a20;color:#5ad48b}
 .noready{font-size:13px;margin-top:10px;padding:6px 12px;border-radius:8px;background:#2a1b1b;color:#ff6b6b}
</style></head><body>
<h1>TRACE 遥控建图</h1>
<div class="hint">按住方向键开车，松手即停。窗口别关 —— 关闭后 0.5 s 自动刹车。</div>
<div id="ready" class="noready">等待链路…</div>
<div class="pad">
  <div class="sp"></div><button data-lin="1" data-ang="0">↑</button><div class="sp"></div>
  <button data-lin="0" data-ang="1">←</button><button data-lin="0" data-ang="0">■</button><button data-lin="0" data-ang="-1">→</button>
  <div class="sp"></div><button data-lin="-1" data-ang="0">↓</button><div class="sp"></div>
</div>
<div class="row"><span>速度</span><input id="spd" type="range" min="20" max="100" value="55"><span id="spdv">55%</span></div>
<button id="estop" style="margin-top:12px;width:270px;padding:12px;font-size:15px;background:#3a1418;border-color:#7d2733">■ 急停</button>
<div class="stat" id="stat">—</div>
<script>
let lin=0, ang=0, scale=0.55, timer=null;
const spd=document.getElementById('spd'), spdv=document.getElementById('spdv');
spd.oninput=()=>{scale=spd.value/100; spdv.textContent=spd.value+'%';};
function send(){
  fetch('/cmd',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({lin:lin,ang:ang,scale:scale})}).catch(()=>{});
}
function drive(el){
  const l=+el.dataset.lin, a=+el.dataset.ang;
  if(l===0&&a===0){lin=0;ang=0;}else{lin=l;ang=a;}
  send();
}
document.querySelectorAll('button').forEach(btn=>{
  const press=e=>{e.preventDefault();btn.classList.add('on');drive(btn);
    clearInterval(timer);timer=setInterval(send,120);};
  const release=e=>{e.preventDefault();btn.classList.remove('on');
    clearInterval(timer);timer=null;lin=0;ang=0;send();};
  btn.addEventListener('pointerdown',press);
  btn.addEventListener('pointerup',release);
  btn.addEventListener('pointerleave',release);
  btn.addEventListener('pointercancel',release);
});
document.addEventListener('contextmenu',e=>e.preventDefault());
document.getElementById('estop').addEventListener('click',()=>{
  lin=0;ang=0;clearInterval(timer);timer=null;
  fetch('/stop',{method:'POST'}).catch(()=>{});
});
async function poll(){
  try{
    const r=await fetch('/state');const d=await r.json();
    document.getElementById('stat').innerHTML =
      'odom &nbsp;x '+d.x.toFixed(2)+'  y '+d.y.toFixed(2)+'  θ '+(d.th*57.3).toFixed(0)+'°<br>'+
      'gate &nbsp;'+(d.armed?'<span class="v">armed</span>':'<span class="bad">'+d.reason+'</span>');
    const el=document.getElementById('ready');
    if(d.armed){el.className='ready';el.textContent='可以开始开';}
    else{el.className='noready';el.textContent='等待 arm：'+d.reason;}
  }catch(e){}
  setTimeout(poll,400);
}
poll();
setInterval(()=>{if(!timer){lin=0;ang=0;send();}},5000);
</script></body></html>"""


class Teleop(Node):
    def __init__(self):
        super().__init__('trace_teleop_web')
        self.pub = self.create_publisher(Twist, '/trace/cmd_requested', 1)
        self.armcli = self.create_client(SetBool, '/trace/arm')
        self.stopcli = self.create_client(Trigger, '/trace/stop')
        self._arm_at = 0.0
        self._stop_at = 0.0
        self.state = {'x': 0.0, 'y': 0.0, 'th': 0.0, 'armed': False, 'reason': 'disarmed',
                      'at': 0.0, 'gate_at': 0.0}
        self.cmd = {'lin': 0.0, 'ang': 0.0, 'at': 0.0}
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, '/trace/gate_state', self.on_gate, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick)

    def on_odom(self, m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        self.state.update(x=p.x, y=p.y, th=2 * math.atan2(q.z, q.w), at=time.monotonic())

    def on_gate(self, m):
        try:
            d = json.loads(m.data)
        except Exception:
            return
        self.state.update(armed=bool(d.get('armed')), reason=str(d.get('reason')),
                          gate_at=time.monotonic())

    def set_cmd(self, lin, ang, scale):
        v = max(-1.0, min(1.0, float(lin))) * VMAX * max(0.2, min(1.0, float(scale)))
        w = max(-1.0, min(1.0, float(ang))) * WMAX * max(0.2, min(1.0, float(scale)))
        self.cmd = {'lin': v, 'ang': w, 'at': time.monotonic()}
        if (v or w) and not self.state['armed']:
            self.try_arm()

    def try_arm(self):
        if time.monotonic() - self._arm_at < 1.0:
            return
        self._arm_at = time.monotonic()
        if self.armcli.service_is_ready():
            self.armcli.call_async(SetBool.Request(data=True))

    def hard_stop(self):
        self.cmd = {'lin': 0.0, 'ang': 0.0, 'at': 0.0}
        for _ in range(5):
            self.pub.publish(Twist())
            time.sleep(0.02)
        if time.monotonic() - self._stop_at > 0.5:
            self._stop_at = time.monotonic()
            if self.stopcli.service_is_ready():
                self.stopcli.call_async(Trigger.Request())

    def tick(self):
        age = time.monotonic() - self.cmd['at']
        m = Twist()
        if age <= DEADMAN:
            m.linear.x = self.cmd['lin']
            m.angular.z = self.cmd['ang']
        self.pub.publish(m)

    def snapshot(self):
        d = dict(self.state)
        d['odom_fresh'] = (time.monotonic() - self.state['at']) < 1.0
        d['gate_fresh'] = (time.monotonic() - self.state['gate_at']) < 1.5
        d['deadman'] = DEADMAN
        return d


NODE = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            self._send(200, PAGE.encode('utf-8'), 'text/html; charset=utf-8')
        elif self.path == '/state':
            self._send(200, json.dumps(NODE.snapshot()).encode(), 'application/json')
        else:
            self._send(404, b'not found', 'text/plain')

    def do_POST(self):
        if self.path == '/stop':
            NODE.hard_stop()
            self._send(200, b'{"ok":true}', 'application/json')
            return
        if self.path != '/cmd':
            self._send(404, b'not found', 'text/plain')
            return
        n = int(self.headers.get('Content-Length') or 0)
        try:
            d = json.loads(self.rfile.read(n) or b'{}')
        except Exception:
            self._send(400, b'bad json', 'text/plain')
            return
        NODE.set_cmd(d.get('lin', 0), d.get('ang', 0), d.get('scale', 0.5))
        self._send(200, b'{"ok":true}', 'application/json')


def main():
    global NODE
    rclpy.init()
    NODE = Teleop()
    threading.Thread(target=rclpy.spin, args=(NODE,), daemon=True).start()
    srv = ThreadingHTTPServer(('127.0.0.1', PORT), Handler)
    print('TELEOP_LISTENING http://localhost:%d' % PORT, flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        m = Twist()
        for _ in range(5):
            NODE.pub.publish(m)
            time.sleep(0.02)
        srv.server_close()
        NODE.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
