import ipaddress
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit


class Renderer:
    def __init__(self, port=8765, host='127.0.0.1', realtime=True):
        self.lock = threading.Lock()
        self.latest = b'{}'
        self.track = b'{}'
        self.controls = [0, 0, 0, 0, 0]
        self.control_time = 0
        self.realtime = realtime
        self.deadline = None
        renderer = self
        html = Path(__file__).with_name('viewer.html').read_bytes()
        car = Path(__file__).with_name('car_mesh.bin').read_bytes()

        class Handler(BaseHTTPRequestHandler):
            def valid_host(self):
                host = self.headers.get('Host', '').rsplit(':', 1)[0].strip('[]')
                try:
                    ipaddress.ip_address(host)
                    return True
                except ValueError:
                    return host == 'localhost'

            def do_GET(self):
                if not self.valid_host():
                    self.send_error(403)
                    return
                paths = {'/': ('text/html; charset=utf-8', html), '/car': ('application/octet-stream', car),
                         '/track': ('application/json', renderer.track), '/state': ('application/json', renderer.latest)}
                path = urlsplit(self.path).path
                if path not in paths:
                    self.send_error(404)
                    return
                content_type, body = paths[path]
                self.send_response(200)
                self.send_header('Content-Type', content_type)
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_POST(self):
                if not self.valid_host() or self.path != '/controls' or self.headers.get('Origin') != 'http://' + self.headers.get('Host', ''):
                    self.send_error(403)
                    return
                try:
                    length = int(self.headers.get('Content-Length', '0'))
                    if length < 1 or length > 128:
                        raise ValueError()
                    keys = json.loads(self.rfile.read(length))
                    if not isinstance(keys, list) or len(keys) != 4 or any(type(key) is not bool for key in keys):
                        raise ValueError()
                except (ValueError, json.JSONDecodeError):
                    self.send_error(400)
                    return
                left, right, up, down = keys
                with renderer.lock:
                    renderer.controls = [int(right) - int(left), int(up), int(down), 0, 0]
                    renderer.control_time = time.monotonic()
                self.send_response(204)
                self.end_headers()

            def log_message(self, format, *args):
                pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.url = f'http://{host}:{self.server.server_port}'

    def action(self):
        with self.lock:
            return self.controls.copy() if time.monotonic() - self.control_time < 0.5 else [0, 0, 0, 0, 0]

    def reset(self, state):
        track = state.track
        self.track = json.dumps({'center': track.waypoints.tolist(), 'widths': track.half_widths.tolist()}, allow_nan=False).encode()
        self.deadline = None
        self.publish(state, 0.0, False, False, [])

    def publish(self, state, reward, terminated, truncated, reasons, action=None):
        car = state.car
        self.latest = json.dumps({'position': car.position.tolist(), 'yaw': car.yaw,
                                  'speed': float(sum(car.linear_velocity ** 2) ** 0.5), 'reward': reward,
                                  'terminated': terminated, 'truncated': truncated, 'reasons': reasons,
                                  'impulse': car.impulse, 'tick': state.tick_count, 'action': list(action[:3]) if action is not None else [0, 0, 0]}, allow_nan=False).encode()
        if self.realtime and state.tick_count:
            now = time.monotonic()
            self.deadline = max((self.deadline or now) + 0.05, now)
            time.sleep(max(0, self.deadline - time.monotonic()))

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join()
