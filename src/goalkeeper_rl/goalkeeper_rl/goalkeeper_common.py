"""Gemeinsame Definitionen fuer Surrogat-Env UND Gazebo-Env.

Beide Envs muessen EXAKT dieselbe Observation, Action und Reward-Logik benutzen,
sonst funktioniert eine im Surrogat trainierte Policy nicht in Gazebo.

Observation (9D, float32, alles ungefaehr in [-3, 3]):
  0 nx          Ballposition im Bild, horizontal (-1..1)
  1 ny          Ballposition im Bild, vertikal   (-1..1)
  2 nr*NR_SCALE Ballradius im Bild (Tiefe)
  3 vis         1.0 wenn Ball erkannt
  4 dnx*D_SCALE Aenderung von nx seit letztem Step (0 wenn nicht beide sichtbar)
  5 dny*D_SCALE
  6 dnr*DR_SCALE
  7 slide_norm  Schlittenposition / 3.55
  8 t_norm      Zeit seit Schuss / 0.9 s

Action (1D, [-1, 1]): ABSOLUTE Zielposition des Schlittens = act * 3.55 m.
"""
from dataclasses import dataclass, replace
import math
import numpy as np

# ---------------------------------------------------------------- Konstanten
BALL_X0, BALL_Y0, BALL_Z0 = -1.0, 0.0, 0.11
BALL_RADIUS = 0.11          # m (Fussball, Spawnhoehe z=0.11)
GOAL_X = 10.0
GOAL_HALF_WIDTH = 3.66
SLIDE_LIMIT = 3.55
G = 9.81
STEP_DT = 0.06
SLIDE_VMAX = 4.0            # m/s, wie max_slide_vel im alten Env (URDF velocity=4.0)
T_MAX = 0.9                 # laengste Flugzeit des Shooters
OBS_DIM = 9

# Schlitten wie in Gazebo (aus Messung der Sprungantwort angefittet): PD-Regler mit Kraft- und Geschwindigkeitsgrenze
PLANT_MASS = 30.0        # kg  (URDF: 18 kg Chassis + 12 kg Panel)
PLANT_P = 650.0          # position_p_gain
PLANT_D = 220.0          # position_d_gain
PLANT_FMAX = 1000.0      # N   (effort-Limit)
PLANT_VMAX = 4.0         # m/s (velocity-Limit)
PLANT_FRIC = 50.0        # N   (Haftreibung/Coulomb, aus Endwert der Messung)

NR_SCALE = 10.0
D_SCALE = 5.0
DR_SCALE = 30.0


# ---------------------------------------------------------------- Kamera
@dataclass
class CameraModel:
    """Einfaches Pinhole-Modell. WERTE AN DEIN URDF ANPASSEN (siehe check_camera_model.py)."""
    cam_x: float = 9.6           # x-Position der Kamera in der Welt (Tor = 10.0)
    cam_z: float = 1.2           # Hoehe der Kamera ueber Boden
    hfov: float = 1.047            # horizontales Sichtfeld in rad (<horizontal_fov> in der SDF/URDF)
    width: int = 320
    height: int = 240
    follows_keeper: bool = True  # True: Kamera sitzt auf dem Schlitten und faehrt mit (y = slide_pos)
    y_sign: float = 1.0          # +1: Bild rechts = +y der Welt (Kamera schaut in -x). Sonst -1.
    r_min_px: float = 2.5        # wie in _detect_ball
    r_max_px: float = 35.0

    @property
    def f_px(self):
        return (self.width * 0.5) / math.tan(self.hfov * 0.5)

    def project(self, ball, keeper_y):
        """ball=(x,y,z) Welt -> (nx, ny, nr, vis) wie _detect_ball."""
        bx, by, bz = ball
        depth = self.cam_x - bx
        if depth < 0.2:
            return 0.0, 0.0, 0.0, False
        cam_y = keeper_y if self.follows_keeper else 0.0
        u = self.y_sign * (by - cam_y) / depth * self.f_px      # Pixel rechts vom Zentrum
        v = (bz - self.cam_z) / depth * self.f_px               # Pixel ueber dem Zentrum
        r_px = BALL_RADIUS / depth * self.f_px
        nx = u / (self.width * 0.5)
        ny = v / (self.height * 0.5)
        nr = r_px / (min(self.width, self.height) * 0.5)
        vis = (abs(nx) <= 1.0 and abs(ny) <= 1.0 and self.r_min_px <= r_px <= self.r_max_px)
        if not vis:
            return 0.0, 0.0, 0.0, False
        return float(nx), float(ny), float(nr), True

    def unproject(self, nx, ny, nr, keeper_y):
        """(nx, ny, nr) -> Weltposition (x, y, z). Nur fuer die klassische Baseline."""
        r_px = max(nr * min(self.width, self.height) * 0.5, 1e-6)
        depth = self.f_px * BALL_RADIUS / r_px
        cam_y = keeper_y if self.follows_keeper else 0.0
        bx = self.cam_x - depth
        by = cam_y + self.y_sign * nx * (self.width * 0.5) * depth / self.f_px
        bz = self.cam_z + ny * (self.height * 0.5) * depth / self.f_px
        return bx, by, bz


# ---------------------------------------------------------------- Schuss
@dataclass
class Shot:
    target_y: float
    target_z: float
    flight_time: float
    curve_accel: float

    @property
    def vel(self):
        T, a = self.flight_time, self.curve_accel
        vx = (GOAL_X - BALL_X0) / T
        vy = ((self.target_y - BALL_Y0) - 0.5 * a * T * T) / T
        vz = ((self.target_z - BALL_Z0) + 0.5 * G * T * T) / T
        return vx, vy, vz

    def ball_pos(self, t):
        """Analytische Ballposition zur Zeit t seit dem Schuss (wie penalty_shooter.get_launch_velocity)."""
        t = min(max(t, 0.0), self.flight_time)
        vx, vy, vz = self.vel
        return (BALL_X0 + vx * t,
                BALL_Y0 + vy * t + 0.5 * self.curve_accel * t * t,
                BALL_Z0 + vz * t - 0.5 * G * t * t)

    @property
    def y_goal(self):
        return self.target_y


def sample_shot(rng, curve_prob=0.7):
    """Gleiche Verteilung wie penalty_shooter.generate_shot / generate_curve_accel."""
    ty = rng.uniform(-3.2, 3.2)
    tz = rng.uniform(0.3, 2.2)
    T = rng.uniform(0.5, 0.9)
    if rng.random() < curve_prob:
        a = rng.choice([-1.0, 1.0]) * rng.uniform(2.0, 6.0)
    else:
        a = 0.0
    return Shot(float(ty), float(tz), float(T), float(a))


# ---------------------------------------------------------------- Keeper / Auswertung
class KeeperPlant:
    """Schlitten als PD-geregelte Masse: m*a = clip(P*(ziel-x) - D*v, +-Fmax) - Reibung, |v| <= vmax.
    Reproduziert die gemessene Sprungantwort (10%/50%/90% von 3 m nach 0.14/0.44/0.84 s, Spitze 4 m/s)."""

    def __init__(self, mass=PLANT_MASS, p=PLANT_P, d=PLANT_D, fmax=PLANT_FMAX, vmax=PLANT_VMAX, fric=PLANT_FRIC):
        self.m, self.p, self.d, self.fmax, self.vmax, self.fric = mass, p, d, fmax, vmax, fric
        self.x = 0.0
        self.v = 0.0

    def reset(self):
        self.x = 0.0
        self.v = 0.0

    def advance(self, target, dt, sub=0.002):
        """Integriert dt Sekunden; liefert die Positionen nach jedem Teilschritt (fuer exakte Auswertung zum Zeitpunkt T)."""
        target = min(max(float(target), -SLIDE_LIMIT), SLIDE_LIMIT)
        n = max(1, int(round(dt / sub)))
        h = dt / n
        x, v = self.x, self.v
        out = []
        for _ in range(n):
            f = self.p * (target - x) - self.d * v
            f = min(max(f, -self.fmax), self.fmax)
            if abs(v) < 1e-4:
                f = 0.0 if abs(f) <= self.fric else f - math.copysign(self.fric, f)
            else:
                f -= math.copysign(self.fric, v)
            v += f / self.m * h
            v = min(max(v, -self.vmax), self.vmax)
            x += v * h
            if x > SLIDE_LIMIT:
                x, v = SLIDE_LIMIT, min(v, 0.0)
            elif x < -SLIDE_LIMIT:
                x, v = -SLIDE_LIMIT, max(v, 0.0)
            out.append(x)
        self.x, self.v = x, v
        return np.array(out)


def keeper_move(pos, target, dt, vmax=SLIDE_VMAX):
    target = float(np.clip(target, -SLIDE_LIMIT, SLIDE_LIMIT))
    step = float(np.clip(target - pos, -vmax * dt, vmax * dt))
    return float(np.clip(pos + step, -SLIDE_LIMIT, SLIDE_LIMIT))


def interp_keeper(s_prev, s_now, t_prev, t_now, t_eval):
    """Keeperposition genau zum Zeitpunkt t_eval (Ball erreicht die Torebene)."""
    if t_now <= t_prev:
        return s_now
    frac = float(np.clip((t_eval - t_prev) / (t_now - t_prev), 0.0, 1.0))
    return s_prev + (s_now - s_prev) * frac


def judge(y_goal, s_eval, catch_radius):
    if abs(y_goal) > GOAL_HALF_WIDTH:
        return "missed", abs(y_goal - s_eval)
    d = abs(y_goal - s_eval)
    return ("saved" if d <= catch_radius else "goal"), d


# ---------------------------------------------------------------- Observation
class ObsBuilder:
    def __init__(self):
        self.prev = None

    def reset(self):
        self.prev = None

    def build(self, det, slide_pos, elapsed):
        nx, ny, nr, vis = det
        dnx = dny = dnr = 0.0
        if vis and self.prev is not None and self.prev[3]:
            dnx, dny, dnr = nx - self.prev[0], ny - self.prev[1], nr - self.prev[2]
        self.prev = (nx, ny, nr, vis)
        obs = np.array([
            nx, ny, nr * NR_SCALE, 1.0 if vis else 0.0,
            dnx * D_SCALE, dny * D_SCALE, dnr * DR_SCALE,
            slide_pos / SLIDE_LIMIT, elapsed / T_MAX,
        ], dtype=np.float32)
        return np.clip(obs, -5.0, 5.0)


# ---------------------------------------------------------------- Reward
class RewardFn:
    """Dichter Reward (potenzialbasiert) + klarer Save-Bonus.

    phi(s) = -|y_goal - s| / 3.55      (y_goal kommt NUR hier rein, nicht in die Observation)
    r_step = w * (gamma * phi(s') - phi(s)) - c * |a - a_prev|
    Terminal: saved -> +save_bonus * (1 - 0.5 * dist/catch_radius), sonst 0.
    """

    def __init__(self, gamma=0.98, shape_w=4.0, save_bonus=10.0, smooth_c=0.01, catch_radius=0.40):
        self.gamma, self.w, self.bonus, self.c, self.catch = gamma, shape_w, save_bonus, smooth_c, catch_radius

    @staticmethod
    def phi(y_goal, s):
        return -abs(y_goal - s) / SLIDE_LIMIT

    def __call__(self, y_goal_shaping, s_prev, s_now, a_prev, a_now, outcome=None, dist=None):
        r = self.w * (self.gamma * self.phi(y_goal_shaping, s_now) - self.phi(y_goal_shaping, s_prev))
        r -= self.c * abs(a_now - a_prev)
        if outcome == "saved":
            r += self.bonus * (1.0 - 0.5 * min(dist / self.catch, 1.0))
        return float(r)


def randomized_camera(base, rng):
    """Leichte Domain Randomization der Kamera (nicht fuer Vorzeichen/Orientierung!)."""
    return replace(
        base,
        hfov=base.hfov * rng.uniform(0.9, 1.1),
        cam_z=base.cam_z + rng.normal(0.0, 0.1),
        cam_x=base.cam_x + rng.normal(0.0, 0.2),
    )
