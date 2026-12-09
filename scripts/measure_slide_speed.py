import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Float64
from tf2_msgs.msg import TFMessage


class M(Node):
    def __init__(self):
        super().__init__('measure_slide',
                         parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.pub = self.create_publisher(Float64, '/goalkeeper/slide_target', 10)
        self.create_subscription(TFMessage, '/world/goalkeeper_world/dynamic_pose/info', self.cb, 10)
        self.s = []

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def cb(self, msg):
        # keeper_chassis: Pose relativ zum Modell, x=0, z=0, y=Schlittenposition (Ball/Panel/Modell fallen raus)
        ys = [tf.transform.translation.y for tf in msg.transforms
              if abs(tf.transform.translation.x) < 1e-3 and abs(tf.transform.translation.z) < 1e-3]
        if ys:
            self.s.append((self.now(), max(ys, key=abs)))

    def spin_for(self, sec):
        end = self.now() + sec
        while self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.01)


rclpy.init()
m = M()
m.pub.publish(Float64(data=0.0)); m.spin_for(2.5)
t0 = m.now(); y0 = m.s[-1][1] if m.s else 0.0
for _ in range(3):
    m.pub.publish(Float64(data=3.0)); m.spin_for(0.05)
m.spin_for(3.0)
m.pub.publish(Float64(data=0.0))
d = np.array([(t - t0, y - y0) for t, y in m.s if t >= t0])
if len(d) < 10 or np.ptp(d[:, 1]) < 1.0:
    print("Schlitten hat sich nicht bewegt, Daten:", len(d)); raise SystemExit(1)
t, p = d[:, 0], d[:, 1]
print(f"Start y={y0:.3f} | Ende {p[-1]:.3f} m (Ziel 3.0)")
for frac in (0.1, 0.5, 0.9):
    idx = np.argmax(p >= frac * 3.0) if np.any(p >= frac * 3.0) else None
    print(f"  {int(frac*100):2d}% der 3 m erreicht nach: " + (f"{t[idx]:.2f} s" if idx is not None else "nie"))
w = 0.1
v = [(p[j] - p[i]) / (t[j] - t[i]) for i in range(len(t)) for j in [np.searchsorted(t, t[i] + w)] if j < len(t)]
print(f"Spitzengeschwindigkeit (0.1-s-Fenster): {max(v):.2f} m/s")
if p.max() >= 2.7:
    i10, i90 = np.argmax(p >= 0.3), np.argmax(p >= 2.7)
    print(f"Mittlere Geschwindigkeit zwischen 0.3 m und 2.7 m: {2.4 / (t[i90] - t[i10]):.2f} m/s   <- Wert fuer GK_SLIDE_VMAX")
for tt in (0.5, 0.7, 0.9):
    print(f"  Position nach {tt} s: {np.interp(tt, t, p):.2f} m")
rclpy.shutdown()
