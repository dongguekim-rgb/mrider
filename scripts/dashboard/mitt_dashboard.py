#!/usr/bin/env python3
"""
MRider live dashboard: every ROS topic in the browser, with plots.

    MITT_VEHICLE=1 source ros2_ws/setup_env.sh
    python3 scripts/dashboard/mitt_dashboard.py          # http://localhost:8080
    python3 scripts/dashboard/mitt_dashboard.py --port 9000 --host 0.0.0.0

LISTENS ONLY - it publishes nothing, so it is safe in any mode, beside teleop.

  - Discovers topics every 2 s and subscribes to all of them (best effort,
    which also matches reliable publishers).
  - Vehicle panel: /mitt/dbw/status vs /mitt/dbw/command (steering, speed,
    mode, faults, command age), /imu/data.
  - sensor_msgs/LaserScan -> top-down scan view. Image / CompressedImage ->
    live JPEG preview (needs cv2 for raw images).
  - Topic browser: Hz, age, latest message; click any numeric field to plot it.

No external JS or CDN: works on a vehicle laptop with no internet.
"""

import argparse
import base64
import collections
import json
import math
import numbers
import os
import signal
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import threading
import time
from urllib.parse import parse_qs, urlparse

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message

try:
    import cv2
    import numpy as np
except ImportError:  # raw images then show as metadata only
    cv2 = None
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
T0 = time.monotonic()
SERIES_S = 60.0          # history kept per numeric field
SERIES_MAX_HZ = 100.0    # per topic, so a 1 kHz topic does not flood memory
TREE_MAX_HZ = 5.0
IMAGE_MAX_HZ = 5.0
SMALL_ARRAY = 9          # numeric arrays up to this length are expanded into fields
SKIP_SERIES = ('header.', 'stamp.', 'covariance')

QOS = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                 reliability=ReliabilityPolicy.BEST_EFFORT,
                 durability=DurabilityPolicy.VOLATILE)


def now():
    return time.monotonic() - T0


def is_num(v):
    return isinstance(v, numbers.Real)  # int, float, bool and numpy scalars


def walk(msg, prefix, tree_out, flat_out, depth=0):
    """Message -> (display tree, flat {path: number}). Big arrays are summarised."""
    for name in msg.get_fields_and_field_types():
        v = getattr(msg, name)
        path = f'{prefix}{name}'
        if hasattr(v, 'get_fields_and_field_types'):
            sub = {}
            walk(v, path + '.', sub, flat_out, depth + 1)
            tree_out[name] = sub
        elif isinstance(v, (bytes, bytearray)) or (hasattr(v, '__len__') and not isinstance(v, str)):
            n = len(v)
            if n == 0:
                tree_out[name] = []
            elif n <= SMALL_ARRAY and all(is_num(x) for x in v):
                vals = [float(x) for x in v]
                tree_out[name] = [round(x, 6) for x in vals]
                for i, x in enumerate(vals):
                    flat_out[f'{path}[{i}]'] = x
            elif n <= SMALL_ARRAY and hasattr(v[0], 'get_fields_and_field_types'):
                lst = []
                for i, item in enumerate(v):
                    sub = {}
                    walk(item, f'{path}[{i}].', sub, flat_out, depth + 1)
                    lst.append(sub)
                tree_out[name] = lst
            else:
                try:
                    a = [float(x) for x in v[:5000]] if not isinstance(v, (bytes, bytearray)) else None
                    fin = [x for x in a if math.isfinite(x)] if a else []
                    rng = f' min {min(fin):.3g} max {max(fin):.3g}' if fin else ''
                except (TypeError, ValueError):
                    rng = ''
                tree_out[name] = f'<{type(v[0]).__name__ if n else "?"} x {n}{rng}>'
        elif isinstance(v, str):
            tree_out[name] = v if len(v) < 300 else v[:300] + '...'
        elif is_num(v):
            fv = float(v)
            if isinstance(v, numbers.Integral):
                tree_out[name] = bool(v) if isinstance(v, bool) else int(v)
            else:
                tree_out[name] = round(fv, 6) if math.isfinite(fv) else str(fv)
            flat_out[path] = fv
        else:
            tree_out[name] = str(v)[:200]


class Topic:

    def __init__(self, name, type_str):
        self.name = name
        self.type = type_str
        self.count = 0
        self.stamps = collections.deque(maxlen=4000)
        self.last = None
        self.tree = None
        self.tree_t = -1.0
        self.series = {}
        self.series_t = -1.0
        self.scan = None
        self.jpeg = None
        self.image_t = -1.0
        self.image_info = None
        self.error = None


class Collector(Node):

    def __init__(self):
        super().__init__('mitt_dashboard')
        self.lock = threading.Lock()
        self.topics = {}
        self.subs = {}
        self.log = collections.deque(maxlen=500)
        self.log_seq = 0
        self.discover()
        self.create_timer(2.0, self.discover)

    # -- discovery ------------------------------------------------------------
    def discover(self):
        for name, types in self.get_topic_names_and_types():
            if name in self.subs or not types:
                continue
            try:
                cls = get_message(types[0])
            except (AttributeError, ModuleNotFoundError, ValueError) as e:
                with self.lock:
                    t = Topic(name, types[0])
                    t.error = f'type not importable here: {e}'
                    self.topics[name] = t
                self.subs[name] = None
                continue
            with self.lock:
                self.topics[name] = Topic(name, types[0])
            self.subs[name] = self.create_subscription(
                cls, name, lambda m, n=name: self.on_msg(n, m), QOS)

    # -- per message ----------------------------------------------------------
    def on_msg(self, name, m):
        t_now = now()
        tp = self.topics[name]
        kind = tp.type
        with self.lock:
            tp.count += 1
            tp.stamps.append(t_now)
            tp.last = t_now

        if kind in ('sensor_msgs/msg/Image', 'sensor_msgs/msg/CompressedImage'):
            self.on_image(tp, m, t_now)
            return
        if kind == 'sensor_msgs/msg/PointCloud2':
            with self.lock:
                tp.tree = {'header': {'frame_id': m.header.frame_id}, 'width': m.width,
                           'height': m.height, 'point_step': m.point_step,
                           'fields': [f.name for f in m.fields]}
            return

        want_series = t_now - tp.series_t >= 1.0 / SERIES_MAX_HZ
        want_tree = t_now - tp.tree_t >= 1.0 / TREE_MAX_HZ
        if not (want_series or want_tree):
            return
        tree, flat = {}, {}
        try:
            walk(m, '', tree, flat)
        except Exception as e:  # noqa: BLE001 - never kill the executor on one odd message
            tree = {'error': str(e)}
        with self.lock:
            if want_series:
                tp.series_t = t_now
                for k, v in flat.items():
                    if any(s in k for s in SKIP_SERIES) or not math.isfinite(v):
                        continue
                    d = tp.series.get(k)
                    if d is None:
                        d = tp.series[k] = collections.deque()
                    d.append((round(t_now, 4), v))
                    while d and d[0][0] < t_now - SERIES_S:
                        d.popleft()
            if want_tree:
                tp.tree_t = t_now
                tp.tree = tree
            if kind == 'sensor_msgs/msg/LaserScan' and want_tree:
                r = list(m.ranges)
                step = max(1, len(r) // 720)
                tp.scan = {'angle_min': m.angle_min, 'angle_inc': m.angle_increment * step,
                           'range_max': m.range_max, 'range_min': m.range_min,
                           'ranges': [round(x, 3) if math.isfinite(x) else None for x in r[::step]]}

        if name == '/mitt/dbw/event':
            self.add_log('dbw', m.data)
        elif kind == 'rcl_interfaces/msg/Log' and m.level >= 30:
            lvl = {30: 'WARN', 40: 'ERROR', 50: 'FATAL'}.get(m.level, str(m.level))
            self.add_log(lvl, f'[{m.name}] {m.msg}')

    def on_image(self, tp, m, t_now):
        if t_now - tp.image_t < 1.0 / IMAGE_MAX_HZ:
            return
        tp.image_t = t_now
        jpeg, info = None, {}
        if tp.type.endswith('CompressedImage'):
            info = {'format': m.format, 'bytes': len(m.data)}
            if 'jpeg' in m.format or 'jpg' in m.format:
                jpeg = bytes(m.data)
        else:
            info = {'width': m.width, 'height': m.height, 'encoding': m.encoding}
            if cv2 is not None:
                jpeg = self.raw_to_jpeg(m)
        info['frame_id'] = m.header.frame_id
        with self.lock:
            tp.jpeg = jpeg
            tp.image_info = info
            tp.tree = info

    @staticmethod
    def raw_to_jpeg(m):
        try:
            buf = np.frombuffer(bytes(m.data), dtype=np.uint8)
            enc = m.encoding.lower()
            if enc in ('rgb8', 'bgr8'):
                img = buf.reshape(m.height, m.step // 3, 3)[:, :m.width]
                if enc == 'rgb8':
                    img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
            elif enc in ('mono8', '8uc1'):
                img = buf.reshape(m.height, m.step)[:, :m.width]
            elif enc in ('yuv422_yuy2', 'yuyv'):
                img = cv2.cvtColor(buf.reshape(m.height, m.step // 2, 2), cv2.COLOR_YUV2BGR_YUYV)
            elif enc in ('yuv422', 'uyvy'):
                img = cv2.cvtColor(buf.reshape(m.height, m.step // 2, 2), cv2.COLOR_YUV2BGR_UYVY)
            else:
                return None
            if img.shape[1] > 640:
                s = 640 / img.shape[1]
                img = cv2.resize(img, (640, int(img.shape[0] * s)))
            ok, out = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])
            return out.tobytes() if ok else None
        except Exception:  # noqa: BLE001
            return None

    def add_log(self, src, text):
        with self.lock:
            self.log_seq += 1
            self.log.append({'seq': self.log_seq, 't': round(now(), 2), 'src': src, 'msg': text})

    # -- API views ------------------------------------------------------------
    def topics_view(self):
        t = now()
        out = []
        with self.lock:
            for tp in sorted(self.topics.values(), key=lambda x: x.name):
                recent = [s for s in tp.stamps if t - s <= 2.0]
                hz = (len(recent) - 1) / (recent[-1] - recent[0]) if len(recent) > 2 and recent[-1] > recent[0] else 0.0
                out.append({'name': tp.name, 'type': tp.type, 'count': tp.count,
                            'hz': round(hz, 1),
                            'age': None if tp.last is None else round(t - tp.last, 2),
                            'fields': sorted(tp.series.keys()),
                            'scan': tp.scan is not None,
                            'image': tp.jpeg is not None,
                            'error': tp.error})
        return {'t': round(t, 3), 'topics': out,
                'domain': os.environ.get('ROS_DOMAIN_ID', '0'),
                'vehicle': os.environ.get('MITT_VEHICLE', '')}

    def series_view(self, keys, since):
        out = {}
        with self.lock:
            for key in keys:
                topic, _, field = key.partition('::')
                tp = self.topics.get(topic)
                d = tp.series.get(field) if tp else None
                out[key] = [p for p in d if p[0] > since] if d else []
        return {'t': round(now(), 3), 'data': out}

    def tree_view(self, topic):
        with self.lock:
            tp = self.topics.get(topic)
            return {'tree': tp.tree if tp else None}

    def scan_view(self, topic):
        with self.lock:
            tp = self.topics.get(topic)
            return {'scan': tp.scan if tp else None}

    def image_view(self, topic):
        with self.lock:
            tp = self.topics.get(topic)
            return (tp.jpeg if tp else None), (tp.image_info if tp else None)

    def log_view(self, since):
        with self.lock:
            return {'log': [e for e in self.log if e['seq'] > since]}


def make_handler(node):

    class Handler(BaseHTTPRequestHandler):

        def log_message(self, *_a):
            pass

        def send(self, code, body, ctype):
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def json(self, obj):
            self.send(200, json.dumps(obj, allow_nan=False, default=str).encode(), 'application/json')

        def do_GET(self):
            u = urlparse(self.path)
            q = {k: v[0] for k, v in parse_qs(u.query).items()}
            try:
                if u.path in ('/', '/index.html'):
                    with open(os.path.join(HERE, 'index.html'), 'rb') as f:
                        self.send(200, f.read(), 'text/html; charset=utf-8')
                elif u.path == '/api/topics':
                    self.json(node.topics_view())
                elif u.path == '/api/series':
                    keys = [k for k in q.get('keys', '').split(',') if k]
                    self.json(node.series_view(keys, float(q.get('since', -1))))
                elif u.path == '/api/tree':
                    self.json(node.tree_view(q.get('topic', '')))
                elif u.path == '/api/scan':
                    self.json(node.scan_view(q.get('topic', '')))
                elif u.path == '/api/image':
                    jpeg, info = node.image_view(q.get('topic', ''))
                    if q.get('b64'):
                        self.json({'jpeg': base64.b64encode(jpeg).decode() if jpeg else None,
                                   'info': info})
                    elif jpeg:
                        self.send(200, jpeg, 'image/jpeg')
                    else:
                        self.send(204, b'', 'image/jpeg')
                elif u.path == '/api/log':
                    self.json(node.log_view(int(q.get('since', 0))))
                else:
                    self.send(404, b'not found', 'text/plain')
            except (BrokenPipeError, ConnectionResetError):
                pass

    return Handler


def main():
    ap = argparse.ArgumentParser(description='MRider live ROS dashboard (listen only)')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--host', default='127.0.0.1',
                    help='0.0.0.0 to open it from another laptop on the network')
    args = ap.parse_args()

    rclpy.init()
    node = Collector()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(node))
    srv.daemon_threads = True
    # rclpy takes over the signal handlers; make `kill` stop the server cleanly.
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_a: threading.Thread(target=srv.shutdown, daemon=True).start())
    print(f'MRider dashboard: http://localhost:{args.port}  '
          f'(ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")})', flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        srv.server_close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
