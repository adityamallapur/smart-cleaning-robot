#!/usr/bin/env python3
"""Demo panel v2: clean phone page for the three scripted demo moves.

What is REAL on the page: the saved arena map, the live LiDAR scan (rate,
points, nearest obstacle), the odometry estimate, the ROS 2 nodes that are
running, and the brush control. What is SCRIPTED: the robot's motion (fixed
open-loop drive commands, not path-planned). The page says so.

Run it INSTEAD of T7, T8, T10. Needs: T5 drive_controller. For the brush also
T6 and T9. For the live scan and trace also T1 (LiDAR), T2 (robot model) and
T3 (odometry). Page:  http://<pi-ip>:8081

ADD MORE POINTS: add one line to POINTS below, restart this script.
  ('fwd', n) / ('back', n): n steps ('D1', 'D2', 'D3', 'G' or a number)
  ('turnr', p) / ('turnl', p): p pulses (1 ~ 45 deg, 2 ~ 100 deg)
  ('brush',): run the brush
Give each point its heading change in degrees (turn right = negative) and its
distance key so the page can mark it on the map.
"""
import io
import json
import math
import socket
import threading
import time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np
from PIL import Image

# key, label, steps, (heading change in deg for the map marker, distance key)
POINTS = [
    ('front', 'Point 1: Front',
     [('fwd', 'D1'), ('brush',), ('back', 'D1')], (0.0, 'D1')),
    ('diagonal', 'Point 2: Diagonal right',
     [('turnr', 1), ('fwd', 'D2'), ('brush',), ('back', 'D2'), ('turnl', 1)],
     (-45.0, 'D2')),
    ('right', 'Point 3: Right',
     [('turnr', 2), ('fwd', 'D3'), ('brush',), ('back', 'D3'), ('turnl', 2)],
     (-100.0, 'D3')),
    # ('far', 'Point 4: Far front', [('fwd', 'G'), ('brush',), ('back', 'G')],
    #  (0.0, 'G')),
]

CFG = {
    'D1': 25,             # Point 1 leg, steps (1 step = 0.1 s): ~15 cm, tested
    'D2': 25,             # Point 2 leg, steps: ~15 cm
    'D3': 25,             # Point 3 leg, steps: ~15 cm
    'G': 50,              # spare key for extra points
    # distance model: cm = cm_per_step * steps + cm_offset. Taken from ONE
    # measurement (20 steps -> 12 cm) plus the driver's 0.5 s coast: it is
    # an assumption. Measure a long leg and set both numbers to match.
    'cm_per_step': 0.48,
    'cm_offset': 2.4,
    'lin': 0.05,
    'turn_z': 1.4,
    'msgs_per_pulse': 2,
    'pulse_pause': 1.0,
    'coast_wait': 0.8,    # driver stops itself 0.5 s after the last command
    'brush_timeout': 25.0,
    'gap_between_points': 3.0,
    'port': 8081,
    'lidar_x': -0.02,     # laser position on the robot (robot model)
    'align_tol_m': 0.10,  # a scan point is on a wall if within 10 cm
    'align_tol_amcl_m': 0.10,  # AMCL mode: AMCL's own matching is looser
    'align_min_pct': 90.0,  # robot may move only if this % of points match
    'wall_margin_m': 0.20,  # refuse a move that gets the robot centre
                           # closer than this to a map wall
    'scan_yaw_offset_deg': 0.0,
    'source': [-0.654, 0.644, 98.0],   # x, y, heading deg (front = map up)
    'map_yaml': '/home/aditya/smart_cleaning_ws/maps/arena_map_new.yaml',
}


class Aborted(Exception):
    pass


# ------------------------------------------------------------ map picture
class MapView:
    """Original map picture (white free, grey unknown, black walls)."""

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
        self.rows, self.cols = row1 - self.row0, col1 - self.col0
        rgb = np.zeros((reader.height, reader.width, 3), dtype=np.uint8)
        rgb[:, :] = (255, 255, 255)
        rgb[g == -1] = (222, 226, 232)
        rgb[g == 100] = (17, 24, 39)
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


# ----------------------------------------------------------- live data
class LiveData:
    """Holds the latest scan and odometry; computes the shown values."""

    def __init__(self, view, cfg):
        self.view, self.cfg = view, cfg
        self.lock = threading.Lock()
        self.scan = None
        self.scan_times = deque(maxlen=12)
        self.odom_times = deque(maxlen=12)
        self.odom = None          # (x, y, yaw) in the odom frame
        self.base = (0.0, 0.0, 0.0)
        sx, sy, sh = cfg['source']
        self.src = (float(sx), float(sy), math.radians(float(sh)))
        self.trace = []
        self.nodes = []
        self.adj_yaw = 0.0      # user scan alignment, deg (display only)
        self.adj_dx = 0.0       # map-frame shift, m (display only)
        self.adj_dy = 0.0
        self.amcl_fn = None      # returns (x, y, yaw) from AMCL, or None
        self.init_pub_fn = None  # publishes /initialpose
        self.want_amcl = False
        self.pose_mode = 'odom'
        self.run_ref = None      # pose when the current run started
        occ = (view.reader.grid == 100)
        res = view.reader.resolution
        self.near_wall = self._near(occ, cfg['align_tol_m'], res)
        self.near_wall_amcl = self._near(occ, cfg['align_tol_amcl_m'], res)

    @staticmethod
    def _near(occ, tol, res):
        """Map cells within `tol` metres of a wall cell."""
        h, w = occ.shape
        r = max(1, int(math.ceil(tol / res)))
        pad = np.pad(occ, r)
        near = np.zeros_like(occ)
        for dr in range(-r, r + 1):
            for dc in range(-r, r + 1):
                if dr * dr + dc * dc <= r * r:
                    near |= pad[r + dr:r + dr + h, r + dc:r + dc + w]
        return near

    # callbacks (any thread)
    def on_scan(self, msg):
        with self.lock:
            self.scan = msg
            self.scan_times.append(time.monotonic())

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)
        with self.lock:
            self.odom = (p.x, p.y, yaw)
            self.odom_times.append(time.monotonic())

    def rebase(self):
        """The robot is at the source now: odometry delta starts from 0."""
        with self.lock:
            if self.odom is not None:
                self.base = self.odom
            self.trace = []

    def alignment(self):
        """How much of the live scan sits on the map walls (hand
        adjustments are NOT counted: the robot position itself must be
        right)."""
        with self.lock:
            scan = self.scan
        p = self.pose()
        need = float(self.cfg['align_min_pct'])
        if scan is None or p is None:
            return {'ok': False, 'pct': 0.0, 'n': 0, 'need': need,
                    'reason': 'No LiDAR scan or position yet'}
        rd = self.view.reader
        amcl = self.pose_mode == 'amcl'
        mask = self.near_wall_amcl if amcl else self.near_wall
        tol_cm = round(100.0 * self.cfg['align_tol_amcl_m' if amcl
                                        else 'align_tol_m'])
        off = math.radians(self.cfg['scan_yaw_offset_deg'])
        c, s = math.cos(p[2]), math.sin(p[2])
        n = hit = 0
        for i, r in enumerate(scan.ranges):
            if not (scan.range_min < r < scan.range_max) or math.isinf(r) \
                    or math.isnan(r):
                continue
            a = scan.angle_min + i * scan.angle_increment + off
            bx = self.cfg['lidar_x'] + r * math.cos(a)
            by = r * math.sin(a)
            wx = p[0] + c * bx - s * by
            wy = p[1] + s * bx + c * by
            col = int((wx - rd.origin_x) / rd.resolution)
            row = rd.height - 1 - int((wy - rd.origin_y) / rd.resolution)
            n += 1
            if 0 <= row < rd.height and 0 <= col < rd.width \
                    and mask[row, col]:
                hit += 1
        if n < 50:
            return {'ok': False, 'pct': 0.0, 'n': n, 'need': need,
                    'reason': 'Not enough LiDAR points'}
        pct = 100.0 * hit / n
        return {'ok': pct >= need, 'pct': round(pct, 1), 'n': n,
                'need': need, 'reason': '', 'tol_cm': tol_cm,
                'src': 'AMCL' if amcl else 'odometry'}

    def move_clear(self, ref, dh_deg, dist_m):
        """True if the straight leg from ref stays wall_margin_m from walls."""
        rd = self.view.reader
        if not hasattr(self, 'near_margin'):
            self.near_margin = self._near(rd.grid == 100,
                                          self.cfg['wall_margin_m'],
                                          rd.resolution)
        h = ref[2] + math.radians(dh_deg)
        steps = max(2, int(dist_m / 0.02))
        for i in range(1, steps + 1):
            d = dist_m * i / steps
            x, y = ref[0] + d * math.cos(h), ref[1] + d * math.sin(h)
            col = int((x - rd.origin_x) / rd.resolution)
            row = rd.height - 1 - int((y - rd.origin_y) / rd.resolution)
            if not (0 <= row < rd.height and 0 <= col < rd.width):
                return False
            if self.near_margin[row, col] or rd.grid[row, col] == 100:
                return False
        return True

    def amcl_ok(self):
        return self.amcl_fn is not None and self.amcl_fn() is not None

    def pose(self):
        """Robot pose in the map: AMCL scan matching if chosen and
        available, otherwise the odometry estimate."""
        if self.want_amcl and self.amcl_fn is not None:
            p = self.amcl_fn()
            if p is not None:
                self.pose_mode = 'amcl'
                return p
        self.pose_mode = 'odom'
        return self._odom_pose()

    def _odom_pose(self):
        with self.lock:
            if self.odom is None:
                return None
            ox, oy, oyaw = self.odom
            bx, by, byaw = self.base
        dx, dy = ox - bx, oy - by
        c, s = math.cos(byaw), math.sin(byaw)
        ldx, ldy = c * dx + s * dy, -s * dx + c * dy
        sx, sy, sh = self.src
        ch, sh_ = math.cos(sh), math.sin(sh)
        return (sx + ch * ldx - sh_ * ldy, sy + sh_ * ldx + ch * ldy,
                sh + (oyaw - byaw))

    def add_trace(self):
        p = self.pose()
        if p is None:
            return
        with self.lock:
            if not self.trace or math.hypot(
                    p[0] - self.trace[-1][0], p[1] - self.trace[-1][1]) > 0.004:
                self.trace.append((p[0], p[1]))

    @staticmethod
    def _hz(times):
        if len(times) < 2:
            return 0.0
        span = times[-1] - times[0]
        return (len(times) - 1) / span if span > 0 else 0.0

    def metrics(self):
        with self.lock:
            scan = self.scan
            st, ot = list(self.scan_times), list(self.odom_times)
        now = time.monotonic()
        m = {'scan_live': bool(st) and now - st[-1] < 1.5,
             'scan_hz': round(self._hz(st), 1) if st else 0.0,
             'scan_points': 0, 'scan_valid': 0,
             'odom_live': bool(ot) and now - ot[-1] < 1.5,
             'odom_hz': round(self._hz(ot), 1) if ot else 0.0}
        if scan is not None:
            valid = 0
            for r in scan.ranges:
                if scan.range_min < r < scan.range_max and not math.isinf(r) \
                        and not math.isnan(r):
                    valid += 1
            m['scan_points'] = len(scan.ranges)
            m['scan_valid'] = valid
        return m

    def adjust(self, rot=0.0, dx=0.0, dy=0.0, reset=False):
        with self.lock:
            if reset:
                self.adj_yaw = self.adj_dx = self.adj_dy = 0.0
            else:
                y = self.adj_yaw + rot
                self.adj_yaw = (y + 180.0) % 360.0 - 180.0
                self.adj_dx = max(-0.6, min(0.6, self.adj_dx + dx))
                self.adj_dy = max(-0.6, min(0.6, self.adj_dy + dy))

    def begin_run(self):
        """A scripted run starts: remember where the robot is."""
        self.rebase()
        self.run_ref = self.pose() or self.src

    def ref_pose(self, running):
        """Where the markers are anchored: the robot's own start pose."""
        if running and self.run_ref is not None:
            return self.run_ref
        return self.pose() or self.src

    def reset_to_source(self):
        """The robot was placed at its start spot."""
        self.rebase()
        self.run_ref = None
        sx, sy, sh = self.cfg['source']
        with self.lock:
            self.src = (float(sx), float(sy), math.radians(float(sh)))
        if self.init_pub_fn:
            self.init_pub_fn((self.src[0], self.src[1], self.src[2]),
                             0.05, 0.02)

    def apply_alignment(self):
        """Use the hand alignment of the scan as the robot position."""
        p = self.pose()
        if p is None:
            return None
        with self.lock:
            ay, adx, ady = self.adj_yaw, self.adj_dx, self.adj_dy
        if abs(ay) >= 20.0:
            # a big turn means the LiDAR is mounted turned on the robot,
            # not that the robot was placed crooked: keep the robot heading
            yaw = p[2]
            self.cfg['scan_yaw_offset_deg'] = ((self.cfg['scan_yaw_offset_deg']
                                                + ay + 180.0) % 360.0) - 180.0
        else:
            yaw = p[2] + math.radians(ay)
        yaw = (yaw + math.pi) % (2.0 * math.pi) - math.pi
        new = (p[0] + adx, p[1] + ady, yaw)
        with self.lock:
            self.adj_yaw = self.adj_dx = self.adj_dy = 0.0
            self.src = new
            if self.odom is not None:
                self.base = self.odom
            self.trace = []
        if self.init_pub_fn:
            self.init_pub_fn(new, 0.02, 0.01)
        return new

    def adj_info(self):
        with self.lock:
            return {'rot': round(self.adj_yaw, 1),
                    'dx': round(self.adj_dx * 100.0, 1),
                    'dy': round(self.adj_dy * 100.0, 1)}

    def scan_fracs(self, max_points=180):
        with self.lock:
            scan = self.scan
        p = self.pose()
        if scan is None or p is None:
            return []
        n = len(scan.ranges)
        step = max(1, n // max_points)
        with self.lock:
            ay, adx, ady = self.adj_yaw, self.adj_dx, self.adj_dy
        off = math.radians(self.cfg['scan_yaw_offset_deg'] + ay)
        c, s = math.cos(p[2]), math.sin(p[2])
        out = []
        for i in range(0, n, step):
            r = scan.ranges[i]
            if not (scan.range_min < r < scan.range_max) or math.isinf(r) \
                    or math.isnan(r):
                continue
            a = scan.angle_min + i * scan.angle_increment + off
            bx = self.cfg['lidar_x'] + r * math.cos(a)
            by = r * math.sin(a)
            wx = p[0] + c * bx - s * by + adx
            wy = p[1] + s * bx + c * by + ady
            fx, fy = self.view.world_to_frac(wx, wy)
            out.append([round(fx, 4), round(fy, 4)])
        return out


# ---------------------------------------------------------- sequencer
class Sequencer:
    """Runs the scripted steps. io has: twist(vx, wz), trigger(), cancel(),
    brush_listening(), wait_done(timeout, abort_event), on_run_start()."""

    def __init__(self, io, cfg, points):
        self.io, self.cfg = io, cfg
        self.points = {k: (label, steps) for k, label, steps, _ in points}
        self.order = [k for k, _, _, _ in points]
        self.abort = threading.Event()
        self.lock = threading.Lock()
        self.state = 'idle'
        self.message = 'Ready.'
        self.current = ''
        self.step_i = 0
        self.step_n = 0
        self.reached = []
        self.banner = ''
        self.thread = None

    def _check(self):
        if self.abort.is_set():
            raise Aborted()

    def _nap(self, secs):
        end = time.monotonic() + secs
        while True:
            self._check()
            left = end - time.monotonic()
            if left <= 0:
                return
            time.sleep(min(0.05, left))

    def _drive(self, vx, wz, nmsgs):
        for _ in range(int(nmsgs)):
            self._check()
            self.io.twist(vx, wz)
            time.sleep(0.1)

    def _zero(self):
        for _ in range(3):
            self.io.twist(0.0, 0.0)
            time.sleep(0.02)

    def _n(self, v):
        return self.cfg[v] if isinstance(v, str) else int(v)

    def _step(self, st):
        kind, c = st[0], self.cfg
        if kind in ('fwd', 'back'):
            n = self._n(st[1])
            sign = 1.0 if kind == 'fwd' else -1.0
            cm = n * c['cm_per_step'] + c['cm_offset']
            self.message = ('Driving forward' if sign > 0
                            else 'Driving backward') + f' (about {cm:.0f} cm)'
            self._drive(sign * c['lin'], 0.0, n)
            self._nap(c['coast_wait'])
            self._zero()
        elif kind in ('turnr', 'turnl'):
            p = self._n(st[1])
            sign = -1.0 if kind == 'turnr' else 1.0
            self.message = ('Turning right' if sign < 0
                            else 'Turning left') + f' ({p} pulse' + \
                ('s)' if p != 1 else ')')
            for _ in range(p):
                self._drive(0.0, sign * c['turn_z'], c['msgs_per_pulse'])
                self._nap(c['pulse_pause'])
            self._zero()
        elif kind == 'brush':
            if not self.io.brush_listening():
                self.message = 'Brush skipped: cleaning_manager (T9) not running'
                self._nap(1.0)
                return
            self.message = 'Cleaning: brush running'
            self.io.trigger()
            self.io.wait_done(c['brush_timeout'], self.abort)
            self._check()
        self._nap(0.5)

    def _run(self, keys):
        try:
            self.step_n = sum(len(self.points[k][1]) for k in keys)
            self.step_i = 0
            for i, k in enumerate(keys):
                label, steps = self.points[k]
                self.current = label
                seen_fwd = False
                for st in steps:
                    self._check()
                    self.step_i += 1
                    self._step(st)
                    if st[0] == 'fwd' and not seen_fwd:
                        seen_fwd = True
                        self.reached.append(k)
                        self.banner = 'Reached ' + label.split(':')[0]
                if i < len(keys) - 1:
                    self.message = 'Next point...'
                    self._nap(self.cfg['gap_between_points'])
            self.state, self.message = 'idle', 'Done. Back at the source.'
        except Aborted:
            self._zero()
            self.state, self.message = 'stopped', 'STOPPED. Check the robot.'
        except Exception as e:
            self._zero()
            self.state, self.message = 'stopped', f'Error: {e}'
        finally:
            self.current = ''

    def run(self, name):
        with self.lock:
            if self.state == 'running':
                return False, 'Busy. Wait, or press STOP.'
            if name != 'all' and name not in self.points:
                return False, 'Unknown point.'
            keys = self.order if name == 'all' else [name]
            self.abort.clear()
            self.state, self.message = 'running', 'Starting...'
            self.reached, self.banner = [], ''
            self.io.on_run_start()
            self.thread = threading.Thread(target=self._run, args=(keys,),
                                           daemon=True)
            self.thread.start()
        return True, 'Started.'

    def stop(self):
        self.abort.set()
        for _ in range(5):
            self.io.twist(0.0, 0.0)
            time.sleep(0.02)
        self.io.cancel()
        with self.lock:
            self.state, self.message = 'stopped', 'STOPPED. Check the robot.'
        return True, 'Stopped.'

    def status(self):
        return {'state': self.state, 'message': self.message,
                'point': self.current, 'step_i': self.step_i,
                'step_n': self.step_n, 'reached': list(self.reached),
                'banner': self.banner}


# --------------------------------------------------------------- page
PAGE = """<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Smart Cleaning Robot</title><style>
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,sans-serif;background:#eef1f6;color:#111827}
.wrap{padding:12px;max-width:900px;margin:0 auto}
#stop{width:100%;padding:16px;font-size:20px;font-weight:700;color:#fff;
 background:#b91c1c;border:0;border-radius:12px}
canvas{display:block;margin:12px auto;border-radius:10px;background:#fff;
 box-shadow:0 1px 3px #0003;touch-action:manipulation}
#msg{text-align:center;font-size:17px;margin:6px 0}
#go{width:100%;padding:18px;font-size:19px;font-weight:700;color:#fff;
 background:#16a34a;border:0;border-radius:12px}
#go:disabled{background:#9ca3af}
</style></head><body><div class="wrap">
<button id="stop" onclick="post('/api/stop')">&#9888; EMERGENCY STOP</button>
<canvas id="cv"></canvas>
<div id="msg">Tap P1, P2 or P3 on the map.</div>
<button id="go" disabled onclick="go()">GO</button>
</div><script>
var cv=document.getElementById('cv'),ctx=cv.getContext('2d');
var img=new Image(),ready=false,ST=null,SEL=null,SELL='';
img.onload=function(){ready=true;fit();draw();};img.src='/map.png';
function fit(){var w=Math.min(document.querySelector('.wrap').clientWidth,
 window.innerHeight-200);if(w<100)w=300;
 cv.width=w;cv.height=Math.round(w*img.naturalHeight/img.naturalWidth);}
window.addEventListener('resize',function(){if(ready){fit();draw();}});
function post(u){fetch(u,{method:'POST'}).then(function(r){return r.json();})
 .then(function(j){if(!j.ok)document.getElementById('msg').textContent=j.message;
 poll();});}
function go(){if(SEL)post('/api/run?name='+SEL);}
cv.addEventListener('click',function(e){if(!ST)return;
 var r=cv.getBoundingClientRect(),px=(e.clientX-r.left)*cv.width/r.width,
 py=(e.clientY-r.top)*cv.height/r.height,best=null,bd=1e9;
 ST.targets.forEach(function(t){var d=Math.hypot(t[1]*cv.width-px,t[2]*cv.height-py);
  if(d<bd){bd=d;best=t;}});
 if(best&&bd<=45){SEL=best[3];SELL=best[0];
  document.getElementById('go').disabled=false;
  document.getElementById('go').textContent='GO to '+SELL;}
 draw();});
function draw(){if(!ready||!ST)return;var W=cv.width,H=cv.height;
 ctx.drawImage(img,0,0,W,H);
 ST.targets.forEach(function(t){var x=t[1]*W,y=t[2]*H,
  hit=ST.reached.indexOf(t[3])>=0,sel=(t[3]==SEL),
  col=hit?'#16a34a':(sel?'#f97316':'#2563eb');
  ctx.beginPath();ctx.arc(x,y,14,0,6.2832);ctx.fillStyle=col;ctx.fill();
  ctx.fillStyle='#fff';ctx.font='bold 12px sans-serif';
  ctx.fillText(t[0],x-8,y+4);});
 ctx.beginPath();ctx.arc(ST.sx*W,ST.sy*H,7,0,6.2832);ctx.fillStyle='#111827';
 ctx.fill();}
function poll(){fetch('/api/status').then(function(r){return r.json();})
 .then(function(j){ST=j;var m=document.getElementById('msg');
 if(j.state=='running')m.textContent=(j.point||'')+': '+j.message;
 else if(j.banner&&j.state=='idle')m.textContent=j.banner+'. '+j.message;
 else if(j.state=='stopped')m.textContent='STOPPED.';
 draw();}).catch(function(){});}
setInterval(poll,500);poll();
</script></body></html>"""


def build_status(seq, live, view, targets, nodes):
    s = seq.status()
    p = live.pose()
    s['pose_mode'] = live.pose_mode
    s['metrics'] = live.metrics()
    s['adj'] = live.adj_info()
    s['want_amcl'] = live.want_amcl
    ref = live.src
    s['src'] = [round(ref[0], 3), round(ref[1], 3),
                round(math.degrees(ref[2]), 1)]
    s['align'] = live.alignment()
    s['lidar_offset'] = round(live.cfg['scan_yaw_offset_deg'], 1)
    s['amcl_ok'] = live.amcl_ok()
    s['wm'] = view.cols * view.reader.resolution
    s['hm'] = view.rows * view.reader.resolution
    s['sx'], s['sy'] = view.world_to_frac(ref[0], ref[1])
    s['targets'] = targets(ref) if callable(targets) else targets
    s['nodes'] = nodes
    if p is None:
        s.update(rx=None, ry=None, ryaw=0.0, px=None, py=None)
    else:
        fx, fy = view.world_to_frac(p[0], p[1])
        s.update(rx=round(fx, 4), ry=round(fy, 4), ryaw=round(p[2], 3),
                 px=round(p[0], 2), py=round(p[1], 2))
    with live.lock:
        tr = list(live.trace)
    step = max(1, len(tr) // 300)
    s['trace'] = [[round(a, 4), round(b, 4)] for a, b in
                  (view.world_to_frac(x, y) for x, y in tr[::step])]
    return s


def make_targets(live, view, cfg, points, ref=None):
    sx, sy, sh = ref if ref is not None else live.src
    out = []
    for i, (key, label, _, (dh, dk)) in enumerate(points, 1):
        n = cfg[dk] if isinstance(dk, str) else int(dk)
        d = (n * cfg['cm_per_step'] + cfg['cm_offset']) / 100.0
        h = sh + math.radians(dh)
        fx, fy = view.world_to_frac(sx + d * math.cos(h), sy + d * math.sin(h))
        out.append([f'P{i}', round(fx, 4), round(fy, 4), key, label])
    return out


def make_handler(seq, live, view, targets, get_nodes):
    page = PAGE.replace('__POINTS__', json.dumps(
        [[k, label] for k, (label, _) in seq.points.items()]))

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype='application/json'):
            data = body if isinstance(body, bytes) else body.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            p = urlparse(self.path).path
            if p == '/':
                self._send(200, page, 'text/html; charset=utf-8')
            elif p == '/map.png':
                self._send(200, view.png, 'image/png')
            elif p == '/api/status':
                self._send(200, json.dumps(
                    build_status(seq, live, view, targets, get_nodes())))
            elif p == '/api/scan':
                self._send(200, json.dumps({'pts': live.scan_fracs()}))
            else:
                self._send(404, '{}')

        def do_POST(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path == '/api/stop':
                ok, msg = seq.stop()
            elif u.path == '/api/run':
                ok, msg = seq.run(q.get('name', [''])[0])
            elif u.path == '/api/scanadj':
                try:
                    if q.get('reset', ['0'])[0] == '1':
                        live.adjust(reset=True)
                    else:
                        live.adjust(float(q.get('rot', ['0'])[0]),
                                    float(q.get('dx', ['0'])[0]),
                                    float(q.get('dy', ['0'])[0]))
                    ok, msg = True, 'Scan adjusted.'
                except ValueError:
                    ok, msg = False, 'Bad value.'
            elif u.path == '/api/applyadj':
                if seq.state == 'running':
                    ok, msg = False, 'Busy. Wait, or press STOP.'
                elif live.apply_alignment() is None:
                    ok, msg = False, 'No position yet (is odometry running?).'
                else:
                    ok, msg = True, ('Alignment used as the robot position. '
                                     'LiDAR mounting offset: %.0f deg.'
                                     % live.cfg['scan_yaw_offset_deg'])
            elif u.path == '/api/here':
                if seq.state == 'running':
                    ok, msg = False, 'Busy. Wait, or press STOP.'
                else:
                    live.reset_to_source()
                    ok, msg = True, 'Position reset to the source.'
            else:
                return self._send(404, '{}')
            self._send(200, json.dumps({'ok': ok, 'message': msg}))

    return H


def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Bool
    from robot_navigation.map_reader import MapReader

    rclpy.init()
    node = rclpy.create_node('demo_panel')
    for k in ('D1', 'D2', 'D3', 'G', 'port'):
        node.declare_parameter(k, CFG[k])
        CFG[k] = int(node.get_parameter(k).value)
    for k in ('cm_per_step', 'cm_offset', 'scan_yaw_offset_deg', 'lidar_x',
              'align_tol_m', 'align_tol_amcl_m', 'align_min_pct'):
        node.declare_parameter(k, float(CFG[k]))
        CFG[k] = float(node.get_parameter(k).value)
    node.declare_parameter('source', [float(v) for v in CFG['source']])
    CFG['source'] = [float(v) for v in node.get_parameter('source').value]
    node.declare_parameter('map_yaml', CFG['map_yaml'])
    CFG['map_yaml'] = node.get_parameter('map_yaml').value

    view = MapView(MapReader(CFG['map_yaml']))
    live = LiveData(view, CFG)
    cmd = node.create_publisher(Twist, '/cmd_vel', 10)
    trig = node.create_publisher(Bool, '/cleaning/trigger', 10)
    canc = node.create_publisher(Bool, '/cleaning/cancel', 10)
    done = threading.Event()

    def on_done(msg):
        if msg.data:
            done.set()
    node.create_subscription(Bool, '/cleaning/done', on_done, 10)
    node.create_subscription(LaserScan, '/scan', live.on_scan,
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', live.on_odom, 10)

    class IO:
        def twist(self, vx, wz):
            m = Twist()
            m.linear.x = float(vx)
            m.angular.z = float(wz)
            cmd.publish(m)

        def trigger(self):
            done.clear()
            trig.publish(Bool(data=True))

        def cancel(self):
            canc.publish(Bool(data=True))

        def brush_listening(self):
            return trig.get_subscription_count() > 0

        def wait_done(self, timeout, abort):
            t0 = time.monotonic()
            while not done.is_set() and time.monotonic() - t0 < timeout:
                if abort.is_set():
                    return False
                time.sleep(0.1)
            return done.is_set()

        def on_run_start(self):
            live.begin_run()

        def can_move(self, keys=()):
            ref = live.pose() or live.src
            for k in keys:
                for key, label, _, (dh, dk) in POINTS:
                    if key != k:
                        continue
                    n = CFG[dk] if isinstance(dk, str) else int(dk)
                    dist = (n * CFG['cm_per_step'] + CFG['cm_offset']) / 100.0
                    if not live.move_clear(ref, dh, dist):
                        return False, (label + ' would hit a wall from where '
                                       'the robot is now. Move the robot to the '
                                       'source and press "I placed the robot at '
                                       'the source".')
            al = live.alignment()
            if al['ok']:
                return True, ''
            if al['reason']:
                return False, 'Align the bot to move. ' + al['reason'] + '.'
            return False, ('Align the bot to move. Only %.0f%% of the LiDAR '
                           'scan is within %d cm of the map walls (need %.0f%%).'
                           % (al['pct'], al['tol_cm'], al['need']))

    seq = Sequencer(IO(), CFG, POINTS)

    def targets(ref=None):
        return make_targets(live, view, CFG, POINTS, ref)

    def get_nodes():
        try:
            names = sorted({n.lstrip('/') for n in node.get_node_names()
                            if not n.startswith('_')})
        except Exception:
            names = []
        return [n for n in names if n != 'demo_panel']

    node.create_timer(0.2, lambda: live.add_trace()
                      if seq.state == 'running' else None)
    server = ThreadingHTTPServer(
        ('0.0.0.0', CFG['port']),
        make_handler(seq, live, view, targets, get_nodes))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('10.255.255.255', 1))
        ip = s.getsockname()[0]
        s.close()
    except Exception:
        ip = '<pi-ip>'
    node.get_logger().info(f'Demo panel ready: http://{ip}:{CFG["port"]}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        seq.stop()
        server.shutdown()
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
