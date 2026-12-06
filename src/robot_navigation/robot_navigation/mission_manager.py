"""Mission manager with an interactive map on a phone web page.

Open  http://<pi-ip>:8080  on the phone (same hotspot):
  1. tap a point on the map  (red = not allowed, white = allowed)
  2. press GO
The robot plans a collision-free path (same A* planner and wall margin as
the navigation manager), drives there, optionally runs the brush for 15 s,
optionally returns to the source, then is ready for the next tap.

RESET stops everything and drives to the source.
"I placed the robot at SOURCE" re-sets the position estimate there.
"""

import json
import io
import math
import queue
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from PIL import Image
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformListener, TransformException

from robot_navigation.map_reader import MapReader
from robot_navigation.astar_planner import AStarPlanner


PAGE = """<!DOCTYPE html>
<html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Cleaning Robot</title>
<style>
 body{font-family:sans-serif;margin:0;padding:12px;background:#f2f4f7;color:#222}
 h1{font-size:19px;margin:0 0 8px}
 #status{padding:10px 12px;border-radius:10px;background:#fff;margin-bottom:10px;
         border-left:8px solid #999}
 #state{font-weight:bold;font-size:17px}
 #msg{margin-top:3px;color:#555;font-size:14px}
 #wrap{position:relative;width:100%;background:#fff;border-radius:10px;overflow:hidden;
       touch-action:manipulation}
 #wrap img,#wrap canvas{display:block;width:100%;height:auto}
 #ov{position:absolute;left:0;top:0}
 .opts{margin:10px 2px;font-size:15px}
 .opts label{display:block;margin:6px 0}
 button{font-size:17px;padding:16px 8px;border:0;border-radius:12px;color:#fff}
 button:disabled{background:#b8c2d0 !important}
 #go{width:100%;background:#2da44e}
 #reset{width:100%;margin-top:10px;background:#d1242f}
 #here{width:100%;margin-top:10px;background:#57606a;font-size:14px;padding:12px}
 .note{font-size:12px;color:#666;margin:8px 2px}
 #estop{position:sticky;top:0;z-index:10;width:100%;margin-bottom:10px;
        background:#b00020;font-size:22px;font-weight:bold;padding:20px 8px;
        box-shadow:0 2px 6px rgba(0,0,0,.4)}
 #sel{font-size:14px;margin:6px 2px;color:#333}
 #alignBtn{width:100%;margin-top:10px;background:#0969da;font-size:15px;padding:13px}
 #alignPanel{display:none;background:#fff;border-radius:10px;padding:10px;margin-top:10px}
 .row{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin:6px 0}
 .row button{font-size:15px;padding:12px 2px;background:#57606a}
 #setpos{width:100%;background:#2da44e;margin-top:6px}
 #cancelAlign{width:100%;background:#6e7781;margin-top:6px;padding:12px}
 .lbl{font-size:13px;color:#444;margin-top:6px}
</style></head><body>
<button id="estop" onclick="estopBot()">&#9888; EMERGENCY STOP</button>
<h1>Smart Cleaning Robot</h1>
<div id="status"><div id="state">Connecting...</div><div id="msg"></div></div>
<div id="wrap"><img id="map" src="/map.png"><canvas id="ov"></canvas></div>
<div class="note">Red-tinted area = too close to a wall (not allowed).
Triangle = robot, green dot = source, orange = selected point.</div>
<div class="opts"><label><input type="checkbox" id="scan" checked>
 Show the LiDAR scan (red dots). If they do not sit on the black walls,
 the robot's position is wrong.</label></div>
<div id="sel">Tap a point on the map.</div>
<div class="opts">
 <label><input type="checkbox" id="clean" checked> Clean at the destination (15 s)</label>
 <label><input type="checkbox" id="ret" checked> Return to source afterwards</label>
</div>
<button id="go" disabled onclick="goBtn()">GO to selected point</button>
<button id="reset" onclick="resetBot()">RESET: stop and go back to source</button>
<button id="here" onclick="hereBot()">I placed the robot at SOURCE (re-set position)</button>
<button id="alignBtn" onclick="toggleAlign()">Set robot position (align scan to walls)</button>
<div id="alignPanel">
 <div class="note">1) Touch the map where the robot really is. Drag to point its
 front. 2) Fine-tune with the buttons until the red dots sit on the black
 walls. 3) Press SET POSITION.</div>
 <div class="lbl">Turn (each press 1&deg; or 5&deg;)</div>
 <div class="row">
  <button onclick="rot(5)">&#8634; 5&deg;</button><button onclick="rot(1)">&#8634; 1&deg;</button>
  <button onclick="rot(-1)">&#8635; 1&deg;</button><button onclick="rot(-5)">&#8635; 5&deg;</button>
 </div>
 <div class="lbl">Move (each press 2 cm)</div>
 <div class="row">
  <button onclick="nudge(-1,0)">&larr;</button><button onclick="nudge(0,-1)">&uarr;</button>
  <button onclick="nudge(0,1)">&darr;</button><button onclick="nudge(1,0)">&rarr;</button>
 </div>
 <button id="setpos" onclick="setPos()">SET POSITION HERE</button>
 <button id="cancelAlign" onclick="toggleAlign()">Cancel</button>
</div>
<script>
const colors={IDLE:'#2da44e',GOING:'#1f6feb',CLEANING:'#bf8700',
              RETURNING:'#8250df',ERROR:'#d1242f',STARTING:'#999'};
const img=document.getElementById('map'),cv=document.getElementById('ov');
let st=null, sel=null, selOk=false, busy=true;
let align=false, cand=null, dragging=false, scanPts=[];
function size(){cv.width=img.naturalWidth;cv.height=img.naturalHeight;draw();}
img.onload=size;
async function post(u){try{const r=await fetch(u,{method:'POST'});return await r.json();}
  catch(e){return {ok:false,message:'No connection'}}}
async function get(u){try{const r=await fetch(u);return await r.json();}
  catch(e){return null}}
cv.addEventListener('click',async ev=>{
  if(align)return;
  const r=cv.getBoundingClientRect();
  const fx=(ev.clientX-r.left)/r.width, fy=(ev.clientY-r.top)/r.height;
  sel={fx:fx,fy:fy}; selOk=false; draw();
  const c=await get('/api/check?fx='+fx+'&fy='+fy);
  selOk=!!(c&&c.ok);
  document.getElementById('sel').textContent=c?c.message:'No connection';
  draw(); updButtons();
});
function fracOf(ev){const r=cv.getBoundingClientRect();
  return [(ev.clientX-r.left)/r.width,(ev.clientY-r.top)/r.height];}
cv.addEventListener('pointerdown',ev=>{
  if(!align)return;ev.preventDefault();
  const p=fracOf(ev);
  cand={fx:p[0],fy:p[1],yaw:(cand?cand.yaw:(st&&st.yaw?st.yaw:0))};
  dragging=true;try{cv.setPointerCapture(ev.pointerId)}catch(e){}draw();});
cv.addEventListener('pointermove',ev=>{
  if(!align||!dragging||!cand)return;
  const p=fracOf(ev),dx=(p[0]-cand.fx)*cv.width,dy=(p[1]-cand.fy)*cv.height;
  if(Math.hypot(dx,dy)>8)cand.yaw=Math.atan2(-dy,dx);draw();});
cv.addEventListener('pointerup',()=>{dragging=false;});
function toggleAlign(){
  align=!align;
  document.getElementById('alignPanel').style.display=align?'block':'none';
  document.getElementById('alignBtn').style.display=align?'none':'block';
  cv.style.touchAction=align?'none':'manipulation';
  if(align){cand=null;sel=null;selOk=false;
    document.getElementById('sel').textContent='Touch the map where the robot is.';
    document.getElementById('scan').checked=true;}
  draw();updButtons();}
function rot(deg){if(cand){cand.yaw+=deg*Math.PI/180;draw();}}
function nudge(sx,sy){if(cand&&st&&st.wm){cand.fx+=sx*0.02/st.wm;cand.fy+=sy*0.02/st.hm;draw();}}
async function setPos(){
  if(!cand){document.getElementById('msg').textContent='Touch the map first.';return;}
  if(!confirm('Set the robot position here? Check the red dots sit on the walls.'))return;
  const r=await post('/api/setpose?fx='+cand.fx+'&fy='+cand.fy+'&yaw='+cand.yaw);
  document.getElementById('msg').textContent=r.message||'';
  if(r.ok)toggleAlign();}
function drawScan(g,fx,fy,yaw){
  if(!st||!st.wm||!scanPts.length)return;
  const c=Math.cos(yaw),s=Math.sin(yaw);g.fillStyle='#e5000f';
  for(const p of scanPts){
    const xw=p[0]*c-p[1]*s,yw=p[0]*s+p[1]*c;
    const X=(fx+xw/st.wm)*cv.width,Y=(fy-yw/st.hm)*cv.height;
    g.fillRect(X-1.5,Y-1.5,3,3);}}
function tri(g,fx,fy,a,col,L){
  const x=fx*cv.width,y=fy*cv.height;g.beginPath();
  g.moveTo(x+Math.cos(a)*L,y+Math.sin(a)*L);
  g.lineTo(x+Math.cos(a+2.5)*L*0.8,y+Math.sin(a+2.5)*L*0.8);
  g.lineTo(x+Math.cos(a-2.5)*L*0.8,y+Math.sin(a-2.5)*L*0.8);
  g.closePath();g.fillStyle=col;g.fill();g.lineWidth=2;g.strokeStyle='#fff';g.stroke();}
function dot(x,y,rad,col){const g=cv.getContext('2d');g.beginPath();
  g.arc(x*cv.width,y*cv.height,rad,0,6.3);g.fillStyle=col;g.fill();
  g.lineWidth=2;g.strokeStyle='#000';g.stroke();}
function draw(){
  const g=cv.getContext('2d');g.clearRect(0,0,cv.width,cv.height);
  const u=Math.max(3,cv.width/60);
  if(st&&st.path&&st.path.length>1){g.beginPath();
    st.path.forEach((p,i)=>{const x=p[0]*cv.width,y=p[1]*cv.height;
      i?g.lineTo(x,y):g.moveTo(x,y)});
    g.strokeStyle='#1f6feb';g.lineWidth=Math.max(2,u/2);g.stroke();}
  if(st&&st.sx!==undefined)dot(st.sx,st.sy,u,'#2da44e');
  if(sel&&!align)dot(sel.fx,sel.fy,u*1.2,selOk?'#fb8500':'#d1242f');
  const showScan=document.getElementById('scan').checked;
  if(align&&cand){
    if(showScan)drawScan(g,cand.fx,cand.fy,cand.yaw);
    tri(g,cand.fx,cand.fy,-cand.yaw,'#fb8500',u*1.8);
  }else if(st&&st.rx!==null&&st.rx!==undefined){
    if(showScan)drawScan(g,st.rx,st.ry,st.yaw);
    tri(g,st.rx,st.ry,st.ryaw,'#1f6feb',u*1.8);
  }
}
function updButtons(){
  document.getElementById('go').disabled=!(selOk&&st&&st.state==='IDLE');
  document.getElementById('reset').disabled=!st||st.state==='STARTING';
  document.getElementById('here').disabled=!st;
  document.getElementById('alignBtn').disabled=!(st&&(st.state==='IDLE'||st.state==='ERROR'));
}
async function goBtn(){
  const c=document.getElementById('clean').checked?1:0, r=document.getElementById('ret').checked?1:0;
  const res=await post('/api/goto?fx='+sel.fx+'&fy='+sel.fy+'&clean='+c+'&ret='+r);
  if(!res.ok)document.getElementById('msg').textContent=res.message;
}
async function estopBot(){await post('/api/estop')}
async function resetBot(){await post('/api/reset')}
async function hereBot(){
  if(confirm('Is the robot physically at the source, facing FRONT?'))
    await post('/api/here')}
async function poll(){
  const s=await get('/api/status');
  if(!s){document.getElementById('state').textContent='Disconnected';
    st=null;updButtons();return;}
  st=s;
  document.getElementById('state').textContent=s.state+(s.target?' - '+s.target:'');
  document.getElementById('msg').textContent=s.message;
  document.getElementById('status').style.borderLeftColor=colors[s.state]||'#999';
  if(document.getElementById('scan').checked){
    const sc=await get('/api/scan');scanPts=(sc&&sc.pts)?sc.pts:[];}
  draw();updButtons();
}
setInterval(poll,700);poll();
</script></body></html>
"""


def local_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('10.255.255.255', 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return '127.0.0.1'


class MapView:
    """Draws the map PNG for the web page and converts taps to world xy."""

    def __init__(self, reader, pad=10, target_px=700):
        self.reader = reader
        g = reader.grid
        occ = np.argwhere(g == 100)
        if len(occ) == 0:
            r0, c0, r1, c1 = 0, 0, reader.height - 1, reader.width - 1
        else:
            r0, c0 = occ.min(axis=0)
            r1, c1 = occ.max(axis=0)
        self.row0 = max(0, int(r0) - pad)
        self.col0 = max(0, int(c0) - pad)
        row1 = min(reader.height, int(r1) + pad + 1)
        col1 = min(reader.width, int(c1) + pad + 1)
        self.rows = row1 - self.row0
        self.cols = col1 - self.col0

        rgb = np.zeros((reader.height, reader.width, 3), dtype=np.uint8)
        rgb[:, :] = (255, 255, 255)
        rgb[g == -1] = (215, 215, 215)
        rgb[reader.inflated_grid & (g != 100)] = (255, 190, 190)
        rgb[g == 100] = (0, 0, 0)
        crop = rgb[self.row0:row1, self.col0:col1]
        scale = max(1, min(8, int(target_px / self.cols)))
        im = Image.fromarray(crop).resize(
            (self.cols * scale, self.rows * scale), Image.NEAREST)
        buf = io.BytesIO()
        im.save(buf, format='PNG')
        self.png = buf.getvalue()

    def world_to_frac(self, x, y):
        r = self.reader
        col_f = (x - r.origin_x) / r.resolution
        row_f = r.height - (y - r.origin_y) / r.resolution
        return ((col_f - self.col0) / self.cols,
                (row_f - self.row0) / self.rows)

    def frac_to_world(self, fx, fy):
        r = self.reader
        col_f = self.col0 + fx * self.cols
        row_f = self.row0 + fy * self.rows
        return (r.origin_x + col_f * r.resolution,
                r.origin_y + (r.height - row_f) * r.resolution)


def make_handler(node):

    class Handler(BaseHTTPRequestHandler):

        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype='application/json'):
            data = body if isinstance(body, bytes) else body.encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        @staticmethod
        def _q(path):
            out = {}
            if '?' in path:
                for kv in path.split('?', 1)[1].split('&'):
                    if '=' in kv:
                        k, v = kv.split('=', 1)
                        out[k] = v
            return out

        def do_GET(self):
            p = self.path.split('?')[0]
            if p in ('/', '/index.html'):
                self._send(200, PAGE, 'text/html; charset=utf-8')
            elif p == '/map.png':
                self._send(200, node.view.png, 'image/png')
            elif p == '/api/status':
                self._send(200, json.dumps(node.status()))
            elif p == '/api/scan':
                self._send(200, json.dumps(node.request_scan()))
            elif p == '/api/check':
                q = self._q(self.path)
                try:
                    res = node.check_point(float(q['fx']), float(q['fy']))
                except Exception:
                    res = {'ok': False, 'message': 'Bad request.'}
                self._send(200, json.dumps(res))
            else:
                self._send(404, json.dumps({'ok': False}))

        def do_POST(self):
            p = self.path.split('?')[0]
            if p == '/api/goto':
                q = self._q(self.path)
                try:
                    res = node.request_goto(
                        float(q['fx']), float(q['fy']),
                        q.get('clean', '1') == '1', q.get('ret', '1') == '1')
                except Exception:
                    res = {'ok': False, 'message': 'Bad request.'}
                self._send(200, json.dumps(res))
            elif p == '/api/estop':
                node.emergency_stop()
                self._send(200, json.dumps({'ok': True,
                                            'message': 'STOPPED.'}))
            elif p == '/api/setpose':
                q = self._q(self.path)
                try:
                    res = node.request_setpose(float(q['fx']), float(q['fy']),
                                               float(q['yaw']))
                except Exception:
                    res = {'ok': False, 'message': 'Bad request.'}
                self._send(200, json.dumps(res))
            elif p == '/api/here':
                self._send(200, json.dumps(node.request_here()))
            elif p == '/api/reset':
                self._send(200, json.dumps(node.request_reset()))
            else:
                self._send(404, json.dumps({'ok': False}))

    return Handler


class MissionManager(Node):

    def __init__(self):
        super().__init__('mission_manager')

        # source = [x, y, yaw_degrees] in the map frame. The robot must be
        # placed here, facing yaw, when it is powered on.
        self.declare_parameter('source', [-0.283, 1.132, 8.0])
        self.declare_parameter(
            'map_yaml',
            '/home/aditya/smart_cleaning_ws/maps/arena_map_new.yaml')
        self.declare_parameter('inflation_radius', 0.335)
        self.declare_parameter('leg_timeout', 120.0)
        self.declare_parameter('clean_timeout', 40.0)
        self.declare_parameter('http_port', 8080)
        self.declare_parameter('auto_initial_pose', True)
        self.declare_parameter('initial_pose_tolerance', 0.35)
        # Arena rectangle: [corner_x, corner_y, axis_yaw_deg, size_u, size_v]
        self.declare_parameter('arena', [-1.037, 0.136, 8.0, 1.771, 1.762])
        self.declare_parameter('wall_stop_margin', 0.25)

        src = [float(v) for v in self.get_parameter('source').value]
        self.source = (src[0], src[1], src[2])
        # (x, y, yaw_deg, sigma_xy_var, sigma_yaw_var) used for /initialpose
        self.start_pose = (src[0], src[1], src[2], 0.25, 0.0685)
        self.leg_timeout = float(self.get_parameter('leg_timeout').value)
        self.clean_timeout = float(self.get_parameter('clean_timeout').value)
        self.init_tol = float(
            self.get_parameter('initial_pose_tolerance').value)
        self.arena = [float(a) for a in self.get_parameter('arena').value]
        self.wall_margin = float(self.get_parameter('wall_stop_margin').value)

        # Same map, inflation and planner as navigation_manager.
        self.reader = MapReader(
            self.get_parameter('map_yaml').value,
            float(self.get_parameter('inflation_radius').value))
        self.planner = AStarPlanner(self.reader)
        self.view = MapView(self.reader)

        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.path_pub = self.create_publisher(Path, '/planned_path', 10)
        self.init_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.clean_pub = self.create_publisher(Bool, '/cleaning/trigger', 10)
        self.cancel_pub = self.create_publisher(Bool, '/cleaning/cancel', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.stop_repeats = 0

        self.create_subscription(
            Bool, '/navigation/goal_reached', self.on_goal_reached, 10)
        self.create_subscription(
            Bool, '/cleaning/done', self.on_clean_done, 10)
        self.create_subscription(Path, '/planned_path', self.on_path, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan,
                                 qos_profile_sensor_data)
        self.scan = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.lock = threading.Lock()
        self.commands = queue.Queue()
        self.path_fracs = []

        auto = bool(self.get_parameter('auto_initial_pose').value)
        self.state = 'STARTING' if auto else 'IDLE'
        self.target = ''
        self.message = ('Starting: setting the start pose...' if auto
                        else 'Ready at source.')
        self.goal_xy = None
        self.opt_clean = True
        self.opt_return = True
        self.leg_start = 0.0
        self.clean_start = 0.0
        self.init_sent = 0
        self.last_init_time = 0.0
        self.pending_goal = None
        self.leg_is_reset = False

        self.timer = self.create_timer(0.2, self.tick)

        port = int(self.get_parameter('http_port').value)
        self.server = ThreadingHTTPServer(('0.0.0.0', port),
                                          make_handler(self))
        self.server_thread = threading.Thread(
            target=self.server.serve_forever, daemon=True)
        self.server_thread.start()
        self.get_logger().info(
            f'Mission manager ready. Phone page: http://{local_ip()}:{port}')

    # ---------- helpers ----------
    def set_state(self, state, message, target=None):
        with self.lock:
            self.state = state
            self.message = message
            if target is not None:
                self.target = target
        self.get_logger().info(f'[{state}] {message}')

    def map_pose(self):
        """(x, y, yaw) of base_link in the map frame, or None."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        q = t.transform.rotation
        yaw = 2.0 * math.atan2(q.z, q.w)
        return t.transform.translation.x, t.transform.translation.y, yaw

    def publish_initial_pose(self):
        x, y, yaw_deg, cxy, cyaw = self.start_pose
        yaw = math.radians(yaw_deg)
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cxy
        cov[7] = cxy
        cov[35] = cyaw
        msg.pose.covariance = cov
        self.init_pub.publish(msg)

    def on_scan(self, msg):
        self.scan = msg

    def scan_points(self, max_points=160):
        """Latest scan as [[x, y], ...] metres in the base_link frame."""
        msg = self.scan
        if msg is None:
            return []
        try:
            t = self.tf_buffer.lookup_transform(
                'base_link', msg.header.frame_id, Time())
        except TransformException:
            return []
        q = t.transform.rotation
        yaw_l = 2.0 * math.atan2(q.z, q.w)
        c, s = math.cos(yaw_l), math.sin(yaw_l)
        tx, ty = t.transform.translation.x, t.transform.translation.y
        n = len(msg.ranges)
        step = max(1, n // max_points)
        out = []
        for i in range(0, n, step):
            r = msg.ranges[i]
            if not (msg.range_min < r < msg.range_max) or math.isinf(r) \
                    or math.isnan(r):
                continue
            a = msg.angle_min + i * msg.angle_increment
            lx, ly = r * math.cos(a), r * math.sin(a)
            out.append([round(tx + c * lx - s * ly, 3),
                        round(ty + s * lx + c * ly, 3)])
        return out

    def send_goal(self, xy):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = float(xy[0])
        msg.pose.position.y = float(xy[1])
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)
        self.leg_start = time.monotonic()

    def wall_distance(self, pose):
        ax, ay, yaw_deg, su, sv = self.arena
        c = math.cos(math.radians(yaw_deg))
        s = math.sin(math.radians(yaw_deg))
        dx, dy = pose[0] - ax, pose[1] - ay
        u = dx * c + dy * s
        v = -dx * s + dy * c
        return min(u, su - u, v, sv - v)

    def stop_robot(self):
        """Hard stop: cancel the path and brush, and send zero speed."""
        self.cancel_motion()
        self.cancel_pub.publish(Bool(data=True))
        self.pending_goal = None
        self.cmd_pub.publish(Twist())
        self.stop_repeats = 15        # keep sending zero for about 3 s

    def emergency_stop(self):
        self.stop_robot()
        try:
            while True:
                self.commands.get_nowait()
        except queue.Empty:
            pass
        self.set_state(
            'ERROR',
            'EMERGENCY STOP. Check the robot, then press RESET (go to '
            'source) or move it to the source and press "I placed the '
            'robot at SOURCE".', '')

    def cancel_motion(self):
        # An empty path makes the motion controller stop and go idle.
        self.path_pub.publish(Path())

    def on_path(self, msg):
        pts = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        step = max(1, len(pts) // 40)
        fr = [self.view.world_to_frac(x, y) for x, y in pts[::step]]
        with self.lock:
            self.path_fracs = fr

    # ---------- checks used by the web page ----------
    def check_point(self, fx, fy):
        if not (0.0 <= fx <= 1.0 and 0.0 <= fy <= 1.0):
            return {'ok': False, 'message': 'Outside the map.'}
        x, y = self.view.frac_to_world(fx, fy)
        try:
            goal = self.reader.world_to_grid(x, y)
        except ValueError:
            return {'ok': False, 'message': 'Outside the map.'}
        if self.reader.grid[goal] == 100:
            return {'ok': False, 'message': 'That is a wall.'}
        if not self.reader.is_free(*goal):
            return {'ok': False,
                    'message': 'Too close to a wall (red area). '
                               'Pick a white point.'}
        pose = self.map_pose()
        if pose is not None:
            try:
                start = self.reader.world_to_grid(pose[0], pose[1])
                path = self.planner.plan(start, goal)
                n = len(path)
            except Exception as error:
                return {'ok': False,
                        'message': f'No safe path from the robot: {error}'}
            return {'ok': True,
                    'message': f'OK: ({x:.2f}, {y:.2f}) m, '
                               f'path of {n} points.'}
        return {'ok': True, 'message': f'OK: ({x:.2f}, {y:.2f}) m.'}

    # ---------- requests from the phone page (HTTP thread) ----------
    def status(self):
        pose = self.map_pose()
        with self.lock:
            out = {
                'state': self.state,
                'target': self.target,
                'message': self.message,
                'path': self.path_fracs,
                'rx': None, 'ry': None, 'ryaw': 0.0,
            }
        sx, sy = self.view.world_to_frac(self.source[0], self.source[1])
        out['sx'], out['sy'] = sx, sy
        out['wm'] = self.view.cols * self.reader.resolution
        out['hm'] = self.view.rows * self.reader.resolution
        out['yaw'] = 0.0
        if pose is not None:
            fx, fy = self.view.world_to_frac(pose[0], pose[1])
            out['rx'], out['ry'] = fx, fy
            out['ryaw'] = -pose[2]          # image y axis points down
            out['yaw'] = pose[2]            # world yaw, radians
        return out

    def request_goto(self, fx, fy, clean, ret):
        with self.lock:
            if self.state != 'IDLE':
                return {'ok': False,
                        'message': f'Busy ({self.state}). Press RESET.'}
        check = self.check_point(fx, fy)
        if not check['ok']:
            return check
        x, y = self.view.frac_to_world(fx, fy)
        self.commands.put(('goto', (x, y), clean, ret))
        return {'ok': True, 'message': 'Accepted.'}

    def request_here(self):
        self.commands.put(('here',))
        return {'ok': True, 'message': 'Re-setting position.'}

    def request_scan(self):
        return {'pts': self.scan_points()}

    def request_setpose(self, fx, fy, yaw_rad):
        if not (0.0 <= fx <= 1.0 and 0.0 <= fy <= 1.0):
            return {'ok': False, 'message': 'Outside the map.'}
        x, y = self.view.frac_to_world(fx, fy)
        self.commands.put(('setpose', x, y, math.degrees(yaw_rad)))
        return {'ok': True,
                'message': f'Setting position to ({x:.2f}, {y:.2f}).'}

    def request_reset(self):
        with self.lock:
            if self.state == 'STARTING':
                return {'ok': False, 'message': 'Still starting.'}
        self.commands.put(('reset',))
        return {'ok': True, 'message': 'Reset accepted.'}

    # ---------- state machine (ROS thread) ----------
    def handle_command(self, cmd):
        if cmd[0] == 'goto':
            with self.lock:
                if self.state != 'IDLE':
                    return
            _, xy, clean, ret = cmd
            self.opt_clean, self.opt_return = clean, ret
            self.goal_xy = xy
            self.leg_is_reset = False
            self.send_goal(xy)
            self.set_state(
                'GOING', f'Driving to ({xy[0]:.2f}, {xy[1]:.2f})...',
                f'({xy[0]:.2f}, {xy[1]:.2f})')
        elif cmd[0] == 'reset':
            # Cancel first, send the new goal 0.5 s later, so the empty
            # "cancel" path can never arrive after the new path.
            self.cancel_motion()
            self.cancel_pub.publish(Bool(data=True))
            self.pending_goal = (self.source[:2], time.monotonic() + 0.5)
            self.leg_is_reset = True
            self.leg_start = time.monotonic() + 0.5
            self.set_state('RETURNING', 'Reset: returning to source...',
                           'source')
        elif cmd[0] in ('here', 'setpose'):
            if cmd[0] == 'here':
                self.start_pose = (self.source[0], self.source[1],
                                   self.source[2], 0.25, 0.0685)
                text = 'Re-setting position at the source...'
            else:
                # Aligned by the person on the map: trust it, small spread.
                self.start_pose = (cmd[1], cmd[2], cmd[3], 0.02, 0.01)
                text = f'Setting position to ({cmd[1]:.2f}, {cmd[2]:.2f})...'
            self.stop_robot()
            self.init_sent = 0
            self.last_init_time = 0.0
            self.set_state('STARTING', text, '')

    def finish_or_return(self):
        if self.opt_return:
            self.leg_is_reset = False
            self.send_goal(self.source[:2])
            self.set_state('RETURNING', 'Returning to source...', 'source')
        else:
            self.set_state('IDLE', 'Arrived. Ready for the next point.', '')

    def on_goal_reached(self, msg):
        if not msg.data:
            return
        with self.lock:
            state = self.state
        if state == 'GOING':
            if self.opt_clean:
                self.clean_start = time.monotonic()
                self.clean_pub.publish(Bool(data=True))
                self.set_state('CLEANING', 'Arrived. Brush running...')
            else:
                self.finish_or_return()
        elif state == 'RETURNING':
            self.set_state('IDLE', 'Back at source. Ready.', '')
        else:
            self.get_logger().info(
                f'Goal reached ignored in state {state}.')

    def on_clean_done(self, msg):
        if not msg.data:
            return
        with self.lock:
            state = self.state
        if state == 'CLEANING':
            self.finish_or_return()

    def tick(self):
        try:
            cmd = self.commands.get_nowait()
            self.handle_command(cmd)
        except queue.Empty:
            pass

        now = time.monotonic()
        with self.lock:
            state = self.state

        if self.stop_repeats > 0:
            if state == 'ERROR':
                self.cmd_pub.publish(Twist())
                self.stop_repeats -= 1
            else:
                self.stop_repeats = 0

        if self.pending_goal is not None and now >= self.pending_goal[1]:
            xy = self.pending_goal[0]
            self.pending_goal = None
            self.send_goal(xy)

        if (state in ('GOING', 'RETURNING') and not self.leg_is_reset
                and now - self.leg_start > 3.0):
            pose = self.map_pose()
            if (pose is not None
                    and self.wall_distance(pose) < self.wall_margin):
                self.stop_robot()
                self.set_state(
                    'ERROR',
                    'Too close to a wall: position estimate is wrong. '
                    'Press RESET, or put the robot at the source and press '
                    '"I placed the robot at SOURCE".')
                return

        if state == 'STARTING':
            self.localize_step(now)
        elif state in ('GOING', 'RETURNING'):
            if now - self.leg_start > self.leg_timeout:
                self.stop_robot()
                self.set_state('ERROR',
                               'Timeout: did not arrive. Press RESET.')
        elif state == 'CLEANING':
            if now - self.clean_start > self.clean_timeout:
                self.get_logger().warn('Cleaning done signal missing.')
                self.finish_or_return()

    def localize_step(self, now):
        pose = self.map_pose()
        if self.init_sent >= 2 and pose is not None:
            dist = math.hypot(pose[0] - self.start_pose[0],
                              pose[1] - self.start_pose[1])
            if dist < self.init_tol:
                self.set_state('IDLE', 'Position set. Ready.', '')
                return
        if now - self.last_init_time >= 1.5:
            self.last_init_time = now
            if self.init_pub.get_subscription_count() > 0:
                self.publish_initial_pose()
                self.init_sent += 1
                self.message = 'Setting start pose...'
            else:
                self.message = 'Waiting for localization (AMCL)...'
            if self.init_sent > 40:
                self.set_state('ERROR', 'Could not localize. Check LiDAR.')

    def destroy_node(self):
        try:
            self.server.shutdown()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
