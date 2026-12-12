"""Diagnose: Warum erkennt die Kamera den Ball nicht?  (RL-Simulation muss laufen.)

  cd ~/mie1075_ws/scripts_v5 && python3 debug_camera.py

Loest EINEN Schuss aus und gibt pro Kamerabild eine Zeile aus. Bilder (Kamerabild | Maske) liegen in /tmp/gk_frames/.
"""
import math
import os
import numpy as np
import cv2
from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, Float64MultiArray
from std_srvs.srv import Trigger
from goalkeeper_rl.goalkeeper_common import CameraModel, BALL_RADIUS
from goalkeeper_rl.topics import BALL_POSE_TOPIC, SHOOT_SERVICE, SHOT_INFO_TOPIC, SLIDE_TARGET_TOPIC

OUT = '/tmp/gk_frames'
os.makedirs(OUT, exist_ok=True)
CAM = CameraModel()


def to_bgr(msg):
    img = np.frombuffer(msg.data, dtype=np.uint8)
    ch = max(1, len(msg.data) // (msg.height * msg.width))
    f = img.reshape((msg.height, msg.width, ch))
    if msg.encoding in ('rgb8', 'rgba8'):
        return cv2.cvtColor(f, cv2.COLOR_RGBA2BGR if ch == 4 else cv2.COLOR_RGB2BGR)
    if msg.encoding == 'bgra8':
        return cv2.cvtColor(f, cv2.COLOR_BGRA2BGR)
    if ch == 1:
        return cv2.cvtColor(f, cv2.COLOR_GRAY2BGR)
    return f.copy()


def detect_all(bgr):
    """Gleiche Pipeline wie _detect_ball, liefert aber alle Kandidaten + beide Masken."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask_raw = cv2.inRange(hsv, np.array([0, 0, 150], np.uint8), np.array([180, 85, 255], np.uint8))
    k = np.ones((3, 3), np.uint8)
    mask = cv2.morphologyEx(mask_raw, cv2.MORPH_OPEN, k)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cands = []
    for c in cnts:
        area = cv2.contourArea(c); per = cv2.arcLength(c, True)
        if per <= 1e-5:
            continue
        circ = 4 * math.pi * area / (per * per)
        (cx, cy), r = cv2.minEnclosingCircle(c)
        ok = area >= 12.0 and circ >= 0.58 and 2.5 <= r <= 35.0
        cands.append(dict(cx=cx, cy=cy, r=r, area=area, circ=circ, ok=ok))
    return hsv, mask_raw, mask, cands


def analyze_frame(bgr, ball, k, elapsed):
    h, w, _ = bgr.shape
    hsv, mask_raw, mask, cands = detect_all(bgr)
    bx, by, bz = ball
    depth = CAM.cam_x - bx
    f = CAM.f_px * (w / CAM.width)
    u = w / 2 + by / depth * f if depth > 0.05 else -1
    v = h / 2 - (bz - CAM.cam_z) / depth * f if depth > 0.05 else -1
    r_pred = BALL_RADIUS / max(depth, 0.05) * f
    inside = 0 <= u < w and 0 <= v < h
    info = dict(inside=inside, center_in_raw=False, det=False, det_near=False)
    txt = f"{k:02d} t={elapsed:4.2f}s ball=({bx:5.2f},{by:5.2f},{bz:4.2f}) pred_px=({u:6.1f},{v:6.1f}) r={r_pred:4.1f}px"
    if inside:
        iu, iv = int(u), int(v)
        win = hsv[max(0, iv - 3):iv + 4, max(0, iu - 3):iu + 4].reshape(-1, 3)
        rr = int(max(4, r_pred + 3))
        raw_win = mask_raw[max(0, iv - rr):iv + rr + 1, max(0, iu - rr):iu + rr + 1]
        info['center_in_raw'] = bool(np.count_nonzero(raw_win) > 0)
        txt += f" | HSV(Mitte)=({int(win[:,0].mean())},{int(win[:,1].mean())},{int(win[:,2].mean())})"
        txt += f" Maske-Pixel nahe Ball={int(np.count_nonzero(raw_win))}"
        near = [c for c in cands if math.hypot(c['cx'] - u, c['cy'] - v) < 12]
        if near:
            c = max(near, key=lambda c: c['area'])
            txt += f" | Kontur nahe: area={c['area']:.0f} circ={c['circ']:.2f} r={c['r']:.1f} -> {'OK' if c['ok'] else 'ABGELEHNT'}"
            info['det_near'] = c['ok']
        else:
            txt += " | keine Kontur nahe Ball (nach Opening/Closing)"
    good = [c for c in cands if c['ok']]
    info['det'] = bool(good)
    if good:
        b = max(good, key=lambda c: c['circ'] * c['area'])
        txt += f" | ERKANNT bei ({b['cx']:.0f},{b['cy']:.0f})"
    else:
        txt += " | NICHTS erkannt"
    vis = bgr.copy()
    if inside:
        cv2.circle(vis, (int(u), int(v)), int(max(r_pred, 3) + 5), (0, 255, 0), 1)
    both = np.hstack([vis, cv2.cvtColor(mask_raw, cv2.COLOR_GRAY2BGR)])
    both = cv2.resize(both, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
    cv2.imwrite(os.path.join(OUT, f"f{k:02d}.png"), both)
    return info, txt


class D(Node):
    def __init__(self):
        super().__init__('gk_cam_debug', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.slide = self.create_publisher(Float64, SLIDE_TARGET_TOPIC, 10)
        self.cli = self.create_client(Trigger, SHOOT_SERVICE)
        self.create_subscription(Image, '/goalkeeper/camera/image', self.on_img, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, BALL_POSE_TOPIC, self.on_pose, 10)
        self.create_subscription(Float64MultiArray, SHOT_INFO_TOPIC, self.on_shot, 10)
        self.ball, self.n_img, self.enc, self.t_kick, self.k, self.rows = None, 0, None, None, 0, []

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_shot(self, msg):
        self.t_kick = self.now()
        self.get_logger().info(f'Schuss: target_y={msg.data[1]:.2f} target_z={msg.data[2]:.2f} T={msg.data[3]:.2f} curve={msg.data[4]:.1f}')

    def on_pose(self, msg):
        p = msg.pose.position
        self.ball = p.x, p.y, p.z

    def on_img(self, msg):
        self.n_img += 1
        self.enc = (msg.encoding, msg.width, msg.height)
        if self.t_kick is None or self.ball is None:
            return
        el = self.now() - self.t_kick
        if not (0.0 <= el <= 1.0):
            return
        self.k += 1
        info, txt = analyze_frame(to_bgr(msg), self.ball, self.k, el)
        self.rows.append(info)
        print(txt, flush=True)

    def spin_for(self, sec):
        end = self.now() + sec
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.01)


if __name__ == '__main__':
    rclpy.init()
    d = D()
    d.slide.publish(Float64(data=0.0)); d.spin_for(2.0)
    if not d.cli.wait_for_service(timeout_sec=5.0):
        raise SystemExit(f'Service {SHOOT_SERVICE} unavailable')
    future = d.cli.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(d, future, timeout_sec=5.0)
    if not future.done():
        raise SystemExit(f'Timed out waiting for {SHOOT_SERVICE}')
    response = future.result()
    if not response.success:
        raise SystemExit(f'{SHOOT_SERVICE}: {response.message}')
    d.spin_for(4.5)
    n = len(d.rows)
    print('\n=== Zusammenfassung ===')
    print(f'Bilder insgesamt empfangen: {d.n_img}   Format (encoding, breite, hoehe): {d.enc}')
    print(f'Bilder waehrend des Schusses ausgewertet: {n}')
    if n:
        print(f"  Ball laut Pose im Bild:            {sum(r['inside'] for r in d.rows)}")
        print(f"  weisse Pixel (Maske) am Ball:      {sum(r['center_in_raw'] for r in d.rows)}")
        print(f"  Erkennung trifft den Ball:         {sum(r['det_near'] for r in d.rows)}")
        print(f"  irgendeine Erkennung (auch falsch): {sum(r['det'] for r in d.rows)}")
    print(f'Bilder zum Ansehen: {OUT}/f01.png ...  (links Kamerabild mit gruenem Kreis am erwarteten Ball, rechts Maske)')
    rclpy.shutdown()
