#!/usr/bin/env python3
"""Die detector: the downward Arducam + YOLO (dice_v3) -> /uav/die/target for the sweep mission.

Publishes /uav/die/target (geometry_msgs/PointStamped, frame base_link): the target die's offset from
the drone in level body FLU metres (x forward, y left), z = YOLO confidence, once per processed frame
in which a die of the `target` colour is seen (the most confident one). Same contract as fake_die.
Nothing is published when no die is seen, before the EKF has a pose, or below `min_height`.

Also publishes /uav/die/status (std_msgs/String JSON, 1 Hz): camera / model state, processing rate,
target, EKF height, the size-based height from the die (cross-check), the latest detection.

Height: EKF local z minus the ground z, where the ground z is the z last seen while disarmed (the same
"height above the takeoff spot" the mission flies). Tilt: roll and pitch from the same pose message.
Pixel -> metres: see die_geometry.py (incl. the `image_top` mounting check before flying).

Debug video: with `record_dir` set, the annotated frames are written to <record_dir>/die_<n>.avi
while the drone is armed (one file per arming).

Live video: with `stream_port` > 0 (default 8081) the annotated frames are also served as an MJPEG stream,
armed or not: open http://<orin>:8081/ in any browser (over Tailscale: http://uav-nd-orin:8081/, over the
USB-C cable: http://192.168.55.1:8081/). Frames are scaled to `stream_width` px and only encoded while
someone is watching. The overlay shows the boxes, the image centre, height, the die's offset and the
mission state (SWEEP / CENTER / HOVER ...). Read-only: the page cannot command anything.

Needs Ultralytics (and PyTorch) in the Python that runs ROS: see wiki/04-missions.md.
"""
import json
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from mavros_msgs.msg import State
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from uav_mission.die_geometry import IMAGE_TOPS, height_from_die, pixel_to_offset, roll_pitch_from_quat

# Live video page: fetches one frame at a time (the newest), so it can't fall behind like a long MJPEG
# stream; if a frame doesn't come within 3 s it retries by itself. /stream is still there for VLC etc.
PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>UAV-ND die camera</title>
<meta name="viewport" content="width=device-width,initial-scale=1"></head>
<body style="margin:0;background:#111;color:#ddd;font-family:sans-serif">
<p style="margin:8px">UAV-ND die camera &middot; <span id="s">connecting...</span></p>
<img id="v" style="width:100%;max-width:1280px;display:block">
<script>
const v = document.getElementById('v'), st = document.getElementById('s');
let seq = -1, n = 0, t0 = Date.now(), last = Date.now();
async function loop() {
  for (;;) {
    const ctl = new AbortController(), to = setTimeout(() => ctl.abort(), 3000);
    try {
      const r = await fetch('/frame.jpg?after=' + seq, {cache: 'no-store', signal: ctl.signal});
      if (r.ok) {
        seq = +(r.headers.get('X-Frame-Seq') || seq);
        const url = URL.createObjectURL(await r.blob()), old = v.src;
        v.src = url; if (old) URL.revokeObjectURL(old);
        n++; last = Date.now();
      }
    } catch (e) {}
    clearTimeout(to);
    const age = (Date.now() - last) / 1000;
    if (Date.now() - t0 > 2000) { st.textContent = (n / ((Date.now() - t0) / 1000)).toFixed(1) + ' fps'
      + (age > 2 ? ' - no new frame for ' + age.toFixed(0) + ' s, retrying' : ''); n = 0; t0 = Date.now(); }
    if (age > 2) await new Promise(res => setTimeout(res, 300));
  }
}
loop();
</script></body></html>"""

DEFAULT_WEIGHTS = os.path.expanduser('~/Documents/uav-nd/agenticROS-Drone/die_tracking/models/dice_v3.pt')


class LatestFrame:
    """Reads the camera in its own thread and keeps only the newest frame (OpenCV queues frames;
    reading them in turn from a slow loop would hand YOLO old images).

    capture_fps limits the work: the camera is asked for that frame rate, and whatever it really
    sends, only up to capture_fps frames a second are DECODED (grab() every frame, which is cheap,
    retrieve() = MJPEG decode only when due). Decoding 1920x1200 MJPEG at 30 fps cost cuVSLAM
    frames on the Orin (2026-12-11)."""

    def __init__(self, source: str, width: int, height: int, capture_fps: float = 10.0):
        self.cap = cv2.VideoCapture(int(source) if source.isdigit() else source, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if capture_fps > 0:
            self.cap.set(cv2.CAP_PROP_FPS, capture_fps)
        self.size = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.camera_fps = float(self.cap.get(cv2.CAP_PROP_FPS) or 0.0)     # what the driver agreed to
        self.period = 1.0 / capture_fps if capture_fps > 0 else 0.0
        self.lock = threading.Lock()
        self.frame, self.t, self.seq, self.n_read, self.n_grab = None, None, 0, 0, 0
        self.running = self.cap.isOpened()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        t_last = 0.0
        while self.running:
            if not self.cap.grab():
                time.sleep(0.05)
                continue
            self.n_grab += 1
            now = time.monotonic()
            if now - t_last < self.period - 0.005:       # not due: skip the decode
                continue
            ok, frame = self.cap.retrieve()
            if not ok:
                continue
            t_last = now
            with self.lock:
                self.frame, self.t, self.seq = frame, now, self.seq + 1
                self.n_read += 1

    def latest(self):
        with self.lock:
            return self.frame, self.t, self.seq

    def close(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()


class DieDetector(Node):
    def __init__(self):
        super().__init__('die_detector')
        P = self.declare_parameter
        self.weights = os.path.expanduser(str(P('weights', DEFAULT_WEIGHTS).value))
        self.target = str(P('target', 'red_dice').value)
        self.conf = float(P('conf', 0.5).value)
        self.imgsz = int(P('imgsz', 640).value)
        self.device = str(P('device', '').value)            # '' = GPU if there is one, else CPU
        self.source = str(P('camera', '0').value)           # /dev/videoN index, or a device / video path
        if self.source.startswith('/dev/v4l/by-id/') and not os.path.exists(self.source):
            # The Arducam's by-id name loses its serial number when it comes up at USB 2 speed
            # (2026-12-11: a half-seated USB 3 plug). Fall back to any Arducam capture device.
            import glob
            found = sorted(glob.glob('/dev/v4l/by-id/usb-Arducam*-video-index0'))
            if found:
                self.get_logger().warn(f'camera {self.source} not found; using {found[0]} '
                                       '(different name = USB 2 speed? re-seat the plug)')
                self.source = found[0]
        self.req_size = (int(P('width', 1920).value), int(P('height', 1200).value))
        self.hfov = float(P('hfov_deg', 82.0).value)
        self.image_top = str(P('image_top', 'forward').value)
        self.min_height = float(P('min_height', 0.5).value)
        self.die_side = float(P('die_side_m', 0.1524).value)
        self.period = 1.0 / float(P('rate_hz', 10.0).value)  # upper limit; YOLO may be slower
        self.capture_fps = float(P('capture_fps', 10.0).value)   # frames decoded per second (0 = all)
        self.record_dir = os.path.expanduser(str(P('record_dir', '').value))
        self.stream_port = int(P('stream_port', 8081).value)     # 0 = no live stream
        self.stream_bind = str(P('stream_bind', '0.0.0.0').value)
        self.stream_width = int(P('stream_width', 640).value)
        self.stream_quality = int(P('stream_quality', 70).value)
        if self.image_top not in IMAGE_TOPS:
            raise SystemExit(f'image_top {self.image_top!r}: use one of {IMAGE_TOPS}')

        self.pose, self.ground_z, self.armed = None, None, False
        self.problem, self.model, self.camera = '', None, None
        self.n_done, self.n_seen, self.t_rate, self.rate, self.cam_rate, self.n_read0 = 0, 0, time.monotonic(), 0.0, 0.0, 0
        self.grab_rate, self.n_grab0 = 0.0, 0
        self.last, self.height = None, None                  # latest detection and height, for the status
        self.running, self.worker = False, None
        self.writer, self.n_video = None, 0
        self.mission_state = ''
        self.jpeg, self.jpeg_seq, self.viewers = None, 0, 0
        self.jpeg_cond = threading.Condition()
        self.t_poll = 0.0                                   # last /frame.jpg request (page polling)
        self.httpd = None

        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(State, '/mavros/state', self.on_state, qos_profile_sensor_data)
        self.create_subscription(String, '/uav/mission/state', self.on_mission, 10)
        self.pub = self.create_publisher(PointStamped, '/uav/die/target', 10)
        self.pub_status = self.create_publisher(String, '/uav/die/status', 10)
        self.create_timer(1.0, self.publish_status)

        self.load_model()
        if self.model is not None:
            self.camera = LatestFrame(self.source, *self.req_size, self.capture_fps)
            if not self.camera.running:
                self.problem = f'camera {self.source} did not open'
            elif self.camera.size != self.req_size:
                self.get_logger().warn(f'camera gives {self.camera.size}, asked for {self.req_size}')
        if self.problem:
            self.get_logger().error(self.problem)
        else:
            self.get_logger().info(f'target {self.target}, camera {self.source} {self.camera.size}, '
                                   f'image top = drone {self.image_top}, weights {self.weights}')
            self.running = True
            self.worker = threading.Thread(target=self.loop, daemon=True)
            self.worker.start()
            if self.stream_port > 0:
                self.start_stream()

    def load_model(self):
        try:
            from ultralytics import YOLO
        except ImportError as e:
            self.problem = f'Ultralytics not installed ({e}): see wiki/04-missions.md'
            return
        if not os.path.exists(self.weights):
            self.problem = f'weights not found: {self.weights}'
            return
        model = YOLO(self.weights)
        if self.target not in model.names.values():
            self.problem = f'unknown target {self.target!r}: choose from {sorted(model.names.values())}'
            return
        if not self.device:
            try:
                import torch
                self.device = '0' if torch.cuda.is_available() else 'cpu'
            except ImportError:
                self.device = 'cpu'
        self.model = model

    # ---- inputs -------------------------------------------------------------------------------
    def on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        self.pose = (p.z, *roll_pitch_from_quat(q.x, q.y, q.z, q.w))
        if not self.armed or self.ground_z is None:
            self.ground_z = p.z                  # on the ground: this is the takeoff height

    def on_state(self, m):
        self.armed = m.armed

    def on_mission(self, m):
        try:
            self.mission_state = json.loads(m.data).get('state', '')
        except ValueError:
            pass

    # ---- detection loop -----------------------------------------------------------------------
    def loop(self):
        last_seq = 0
        while self.running and rclpy.ok():
            t0 = time.monotonic()
            frame, t_frame, seq = self.camera.latest()
            if frame is None or seq == last_seq:
                time.sleep(0.01)
                continue
            last_seq = seq
            pose = self.pose
            try:
                self.process(frame, pose)
            except Exception as e:                                       # keep the node up
                self.get_logger().error(f'detection failed: {e}', throttle_duration_sec=5.0)
            self.n_done += 1
            time.sleep(max(0.0, self.period - (time.monotonic() - t0)))

    def process(self, frame, pose):
        h_img, w_img = frame.shape[:2]
        boxes = self.model.predict(frame, conf=self.conf, imgsz=self.imgsz, device=self.device,
                                   verbose=False)[0].boxes
        dice = []                                            # (conf, (u, v), (x1, y1, x2, y2), label)
        for xyxy, cls, conf in zip(boxes.xyxy.tolist(), boxes.cls.tolist(), boxes.conf.tolist()):
            x1, y1, x2, y2 = xyxy
            dice.append((conf, ((x1 + x2) / 2, (y1 + y2) / 2), (x1, y1, x2, y2), self.model.names[int(cls)]))
        targets = [d for d in dice if d[3] == self.target]
        best = max(targets, key=lambda d: d[0]) if targets else None

        offset = height = None
        if pose is not None and self.ground_z is not None:
            z, roll, pitch = pose
            height = z - self.ground_z
            if best is not None and height >= self.min_height:
                offset = pixel_to_offset(*best[1], w_img, h_img, self.hfov, height, self.image_top, roll, pitch)
        if offset is not None:
            msg = PointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.point.x, msg.point.y, msg.point.z = float(offset[0]), float(offset[1]), float(best[0])
            self.pub.publish(msg)
            self.n_seen += 1
        if best is not None:
            x1, y1, x2, y2 = best[2]
            side = math.sqrt(max(0.0, (x2 - x1) * (y2 - y1)))
            self.last = {'t': time.monotonic(), 'conf': round(best[0], 2), 'px': [round(c) for c in best[1]],
                         'offset': None if offset is None else [round(c, 2) for c in offset],
                         'height_from_die': _r(height_from_die(side, w_img, self.hfov, self.die_side))}
        self.height = height
        recording = bool(self.record_dir and self.armed)
        watched = self.viewers > 0 or time.monotonic() - self.t_poll < 3.0
        if recording or watched:
            self.annotate(frame, dice, offset, height)
        if recording:
            self.record(frame)
        else:
            self.close_video()                               # one file per arming
        if watched:
            self.publish_jpeg(frame)

    # ---- debug video --------------------------------------------------------------------------
    def annotate(self, frame, dice, offset, height):
        h_img, w_img = frame.shape[:2]
        k = w_img / 640.0                                    # sizes readable after scaling to 640 px
        fs, th = 0.6 * k, max(1, round(1.5 * k))
        for conf, (u, v), (x1, y1, x2, y2), label in dice:
            color = (0, 255, 0) if label == self.target else (160, 160, 160)
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), color, th)
            cv2.putText(frame, f'{label} {conf:.2f}', (int(x1), max(int(y1) - int(8 * k), int(20 * k))),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5 * k, color, th)
        cv2.drawMarker(frame, (w_img // 2, h_img // 2), (0, 0, 255), cv2.MARKER_CROSS, int(25 * k), th)
        text = f'h {height:.2f} m' if height is not None else 'h -'
        if offset is not None:
            text += f'  fwd {offset[0]:+.2f}  left {offset[1]:+.2f} m'
        state = (self.mission_state or '-') + ('  ARMED' if self.armed else '')
        for i, line in enumerate((text, f'{state}  target {self.target}')):
            org = (int(10 * k), int((25 + 25 * i) * k))
            cv2.putText(frame, line, org, cv2.FONT_HERSHEY_SIMPLEX, fs, (0, 0, 0), th + max(1, round(2 * k)))
            cv2.putText(frame, line, org, cv2.FONT_HERSHEY_SIMPLEX, fs, (0, 255, 255), th)

    def record(self, frame):
        h_img, w_img = frame.shape[:2]
        if self.writer is None:
            os.makedirs(self.record_dir, exist_ok=True)
            self.n_video += 1
            path = os.path.join(self.record_dir, f'die_{self.n_video:02d}.avi')
            self.writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'MJPG'), 5.0, (w_img, h_img))
            self.get_logger().info(f'recording {path}')
        self.writer.write(frame)

    # ---- live MJPEG stream (browser) -----------------------------------------------------------
    def publish_jpeg(self, frame):
        h_img, w_img = frame.shape[:2]
        if 0 < self.stream_width < w_img:
            frame = cv2.resize(frame, (self.stream_width, round(h_img * self.stream_width / w_img)),
                               interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, self.stream_quality])
        if ok:
            with self.jpeg_cond:
                self.jpeg, self.jpeg_seq = buf.tobytes(), self.jpeg_seq + 1
                self.jpeg_cond.notify_all()

    def next_jpeg(self, after_seq, timeout=2.0):
        with self.jpeg_cond:
            self.jpeg_cond.wait_for(lambda: (self.jpeg is not None and self.jpeg_seq != after_seq)
                                    or not self.running, timeout)
            return self.jpeg, self.jpeg_seq

    def start_stream(self):
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):          # keep the service log quiet
                pass

            def do_GET(self):
                if self.path in ('/', '/index.html'):
                    body = PAGE.encode()
                    self.send_response(200)
                    self.send_header('Content-Type', 'text/html; charset=utf-8')
                    self.send_header('Content-Length', str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                elif self.path.startswith('/frame.jpg'):
                    node.t_poll = time.monotonic()
                    after = -1
                    try:
                        after = int(self.path.split('after=')[1]) if 'after=' in self.path else -1
                    except ValueError:
                        pass
                    jpg, seq = node.next_jpeg(after, timeout=1.5)    # the newest frame, never a queue
                    if jpg is None:
                        self.send_error(503, 'no frame yet')
                        return
                    self.send_response(200)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', str(len(jpg)))
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('X-Frame-Seq', str(seq))
                    self.end_headers()
                    self.wfile.write(jpg)
                elif self.path == '/stream':
                    self.send_response(200)
                    self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                    self.send_header('Cache-Control', 'no-cache')
                    self.end_headers()
                    with node.jpeg_cond:
                        node.viewers += 1
                    seq = -1
                    try:
                        while node.running:
                            jpg, new = node.next_jpeg(seq)
                            if jpg is None or new == seq:
                                continue
                            seq = new
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                             + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                    except (BrokenPipeError, ConnectionResetError):
                        pass
                    finally:
                        with node.jpeg_cond:
                            node.viewers -= 1
                else:
                    self.send_error(404)

        try:
            self.httpd = ThreadingHTTPServer((self.stream_bind, self.stream_port), Handler)
            self.httpd.daemon_threads = True
        except OSError as e:
            self.get_logger().warn(f'live stream off: port {self.stream_port}: {e}')
            return
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.get_logger().info(f'live video: http://<orin>:{self.stream_port}/ (Tailscale: http://uav-nd-orin:'
                               f'{self.stream_port}/)')

    def close_video(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None

    # ---- status -------------------------------------------------------------------------------
    def publish_status(self):
        now = time.monotonic()
        dt = now - self.t_rate
        if dt >= 1.0:
            self.rate = self.n_done / dt
            n_read = self.camera.n_read if self.camera is not None else 0
            n_grab = self.camera.n_grab if self.camera is not None else 0
            self.cam_rate = (n_read - self.n_read0) / dt
            self.grab_rate = (n_grab - self.n_grab0) / dt
            self.n_done, self.n_read0, self.n_grab0, self.t_rate = 0, n_read, n_grab, now
        last = dict(self.last) if self.last else None
        if last:
            last['age_s'] = round(now - last.pop('t'), 1)
        s = {'ok': not self.problem, 'problem': self.problem, 'target': self.target,
             'camera': self.source, 'camera_fps': round(self.cam_rate, 1), 'camera_sent_fps': round(self.grab_rate, 1), 'detect_hz': round(self.rate, 1),
             'device': self.device, 'height': _r(self.height), 'armed': self.armed,
             'published': self.n_seen, 'last': last,
             'stream_port': self.stream_port if self.httpd else 0, 'viewers': self.viewers}
        self.pub_status.publish(String(data=json.dumps(s)))

    def destroy_node(self):
        self.running = False
        with self.jpeg_cond:
            self.jpeg_cond.notify_all()
        if self.httpd is not None:
            self.httpd.shutdown()
        if self.worker is not None:
            self.worker.join(timeout=2.0)
        self.close_video()
        if self.camera is not None:
            self.camera.close()
        super().destroy_node()


def _r(v, nd=2):
    return None if v is None else round(v, nd)


def main():
    rclpy.init()
    node = DieDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl-C / SIGTERM from systemd
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
