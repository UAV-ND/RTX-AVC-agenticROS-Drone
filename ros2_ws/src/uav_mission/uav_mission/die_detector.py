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

Needs Ultralytics (and PyTorch) in the Python that runs ROS: see wiki/04-missions.md.
"""
import json
import math
import os
import threading
import time

import cv2
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from mavros_msgs.msg import State
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from uav_mission.die_geometry import IMAGE_TOPS, height_from_die, pixel_to_offset, roll_pitch_from_quat

DEFAULT_WEIGHTS = os.path.expanduser('~/Documents/uav-nd/agenticROS-Drone/die_tracking/models/dice_v3.pt')


class LatestFrame:
    """Reads the camera in its own thread and keeps only the newest frame (OpenCV queues frames;
    reading them in turn from a slow loop would hand YOLO old images)."""

    def __init__(self, source: str, width: int, height: int):
        self.cap = cv2.VideoCapture(int(source) if source.isdigit() else source, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.size = (int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
        self.lock = threading.Lock()
        self.frame, self.t, self.seq, self.n_read = None, None, 0, 0
        self.running = self.cap.isOpened()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        while self.running:
            ok, frame = self.cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            with self.lock:
                self.frame, self.t, self.seq = frame, time.monotonic(), self.seq + 1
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
        self.req_size = (int(P('width', 1920).value), int(P('height', 1200).value))
        self.hfov = float(P('hfov_deg', 82.0).value)
        self.image_top = str(P('image_top', 'forward').value)
        self.min_height = float(P('min_height', 0.5).value)
        self.die_side = float(P('die_side_m', 0.1524).value)
        self.period = 1.0 / float(P('rate_hz', 10.0).value)  # upper limit; YOLO may be slower
        self.record_dir = os.path.expanduser(str(P('record_dir', '').value))
        if self.image_top not in IMAGE_TOPS:
            raise SystemExit(f'image_top {self.image_top!r}: use one of {IMAGE_TOPS}')

        self.pose, self.ground_z, self.armed = None, None, False
        self.problem, self.model, self.camera = '', None, None
        self.n_done, self.n_seen, self.t_rate, self.rate, self.cam_rate, self.n_read0 = 0, 0, time.monotonic(), 0.0, 0.0, 0
        self.last, self.height = None, None                  # latest detection and height, for the status
        self.running, self.worker = False, None
        self.writer, self.n_video = None, 0

        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.on_pose, qos_profile_sensor_data)
        self.create_subscription(State, '/mavros/state', self.on_state, qos_profile_sensor_data)
        self.pub = self.create_publisher(PointStamped, '/uav/die/target', 10)
        self.pub_status = self.create_publisher(String, '/uav/die/status', 10)
        self.create_timer(1.0, self.publish_status)

        self.load_model()
        if self.model is not None:
            self.camera = LatestFrame(self.source, *self.req_size)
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
        if self.record_dir and self.armed:
            self.record(frame, dice, best, offset, height)
        else:
            self.close_video()                               # one file per arming

    # ---- debug video --------------------------------------------------------------------------
    def record(self, frame, dice, best, offset, height):
        for conf, (u, v), (x1, y1, x2, y2), label in dice:
            color = (0, 255, 0) if label == self.target else (128, 128, 128)
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), color, 2)
            cv2.putText(frame, f'{label} {conf:.2f}', (int(x1), max(int(y1) - 8, 20)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
        h_img, w_img = frame.shape[:2]
        cv2.drawMarker(frame, (w_img // 2, h_img // 2), (0, 0, 255), cv2.MARKER_CROSS, 40, 2)
        text = f'h {height:.2f} m' if height is not None else 'h -'
        if offset is not None:
            text += f'  fwd {offset[0]:+.2f}  left {offset[1]:+.2f} m'
        cv2.putText(frame, text, (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        if self.writer is None:
            os.makedirs(self.record_dir, exist_ok=True)
            self.n_video += 1
            path = os.path.join(self.record_dir, f'die_{self.n_video:02d}.avi')
            self.writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'MJPG'), 5.0, (w_img, h_img))
            self.get_logger().info(f'recording {path}')
        self.writer.write(frame)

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
            self.cam_rate = (n_read - self.n_read0) / dt
            self.n_done, self.n_read0, self.t_rate = 0, n_read, now
        last = dict(self.last) if self.last else None
        if last:
            last['age_s'] = round(now - last.pop('t'), 1)
        s = {'ok': not self.problem, 'problem': self.problem, 'target': self.target,
             'camera': self.source, 'camera_fps': round(self.cam_rate, 1), 'detect_hz': round(self.rate, 1),
             'device': self.device, 'height': _r(self.height), 'armed': self.armed,
             'published': self.n_seen, 'last': last}
        self.pub_status.publish(String(data=json.dumps(s)))

    def destroy_node(self):
        self.running = False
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
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
