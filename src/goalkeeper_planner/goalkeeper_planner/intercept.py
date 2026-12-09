"""Classical "predict and intercept" goalkeeper logic (ROS-free, used by the interceptor
node and by the offline evaluation).

1. ShotEstimator: physics fit of the ball flight from 3D measurements (camera.py).
   Known: penalty spot (X0, Y0, Z0) and gravity. Unknown: kick time t0, vx, vy, vz and
   the lateral curve acceleration a.
     x(t) = X0 + vx * tau                       (tau = t - t0)
     y(t) = Y0 + vy * tau + 0.5 * a * tau^2      (a only once the curve is observable)
     z(t) = Z0 + vz * tau - 0.5 * g * tau^2
   -> arrival time at the goal plane, landing point (y, z).
   Straight-line model right after the kick (good for straight shots after ~0.1 s);
   curve model once tau_max >= curve_after (curve becomes observable after ~0.2-0.3 s).

2. InterceptPlanner: slide immediately to the predicted y. Where the slide will really be
   when the ball arrives is predicted with KeeperPlant (Niklas' PD model of the slide, fitted
   to Gazebo). If the upright keeper would not cover the ball there, tilt the panel (side
   dive) - decided dive_lead s before the arrival and re-checked on every tick.

3. keeper_blocks(): does the keeper geometry (URDF) cover a ball at (y, z) in the goal plane?
"""
import math

import numpy as np

from goalkeeper_planner.goalkeeper_common import (
    BALL_RADIUS, BALL_X0, BALL_Y0, BALL_Z0, G, GOAL_X, SLIDE_LIMIT, KeeperPlant,
)

# ---------------------------------------------------------------- keeper geometry (URDF)
PIVOT_Z = 0.22                  # tilt_joint origin above the chassis
TILT_LIMIT = 1.0
TILT_VMAX = 6.5
# Panel shapes in the panel frame: w = lateral (panel y), u = along the panel (panel z)
_RECT = [(-0.25, 0.0), (0.25, 0.0), (0.25, 1.13), (-0.25, 1.13)]            # rectangle_panel
_DIAMOND = [(0.0, 1.03), (0.725, 1.48), (0.0, 1.93), (-0.725, 1.48)]         # diamond_panel.stl
_CHASSIS = [(-0.425, 0.08), (0.425, 0.08), (0.425, 0.22), (-0.425, 0.22)]    # world dy, z (no tilt)


def _seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    px, py = p
    dx, dy = bx - ax, by - ay
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (ax + t * dx), py - (ay + t * dy))


def _poly_dist(p, poly):
    """Signed distance to a convex polygon: > 0 outside, < 0 inside (minus the depth)."""
    n = len(poly)
    signs = []
    for i in range(n):
        (ax, ay), (bx, by) = poly[i], poly[(i + 1) % n]
        signs.append((bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax))
    d = min(_seg_dist(p, poly[i], poly[(i + 1) % n]) for i in range(n))
    inside = all(s >= 0 for s in signs) or all(s <= 0 for s in signs)
    return -d if inside else d


def keeper_clearance(y_ball, z_ball, slide, tilt):
    """Signed distance from the ball centre to the keeper outline in the goal plane (< 0 = inside)."""
    dy, dz = y_ball - slide, z_ball - PIVOT_Z
    # world -> panel frame (rotation about +x by `tilt`: panel axis leans to -y for tilt > 0)
    c, s = math.cos(tilt), math.sin(tilt)
    w = dy * c + dz * s
    u = -dy * s + dz * c
    d_panel = min(_poly_dist((w, u), _RECT), _poly_dist((w, u), _DIAMOND))
    d_chassis = _poly_dist((dy, z_ball), _CHASSIS)
    return min(d_panel, d_chassis)


def keeper_blocks(y_ball, z_ball, slide, tilt, margin=0.0):
    return keeper_clearance(y_ball, z_ball, slide, tilt) <= BALL_RADIUS + margin


# ---------------------------------------------------------------- estimator
class ShotEstimator:
    def __init__(self, curve_after=0.05, min_points=3, min_curve_points=6, a_max=8.0,
                 start_margin=0.5, vx_range=(5.0, 40.0)):
        # start_margin: a measurement counts as "flying" only 0.5 m past the spot; the depth
        # noise of the resting ball must never pass it (it would bias vx and t0).
        # The curve acceleration is shrunk towards 0 by its own uncertainty (a*a^2/(a^2+(2se)^2)),
        # so the fit moves smoothly from the straight model to the curve model as the bend
        # becomes measurable; curve_after is only a lower bound.
        self.curve_after = curve_after
        self.vx_range = vx_range          # plausible ball speeds towards the goal [m/s]
        self.min_points = min_points
        self.min_curve_points = min_curve_points
        self.a_max = a_max
        self.start_margin = start_margin
        self.reset()

    def reset(self):
        self.pts = []           # (t, x, y, z) of the flying ball

    def add(self, t, x, y, z):
        # only measurements of the flying ball between the penalty spot and the goal
        if BALL_X0 + self.start_margin < x < GOAL_X + 0.3:
            self.pts.append((float(t), float(x), float(y), float(z)))

    @property
    def kicked(self):
        return len(self.pts) >= self.min_points

    def estimate(self):
        if not self.kicked:
            return None
        P = np.asarray(self.pts)
        t, x, y, z = P[:, 0], P[:, 1], P[:, 2], P[:, 3]
        t_ref = t[0]
        vx, b = np.polyfit(t - t_ref, x, 1)
        if not (self.vx_range[0] <= vx <= self.vx_range[1]):
            return None                                  # too few / too noisy points yet
        t0 = t_ref + (BALL_X0 - b) / vx                 # time the ball left the spot
        tau = t - t0
        tau_hit = (GOAL_X - BALL_X0) / vx

        curve = tau.max() >= self.curve_after and len(tau) >= self.min_curve_points
        dy = y - BALL_Y0
        a = 0.0
        if curve:
            A = np.stack([tau, 0.5 * tau ** 2], axis=1)
            coef, *_ = np.linalg.lstsq(A, dy, rcond=None)
            a_raw = float(coef[1])
            resid = dy - A @ coef
            sigma2 = max(float(resid @ resid) / max(len(tau) - 2, 1), 1e-6)
            se_a = math.sqrt(sigma2 * np.linalg.inv(A.T @ A)[1, 1])
            se2 = (2.0 * se_a) ** 2                              # trust the bend at ~2 sigma
            a = a_raw * a_raw ** 2 / (a_raw ** 2 + se2)          # shrink while not significant
            a = float(np.clip(a, -self.a_max, self.a_max))
            curve = abs(a) > 0.5 * abs(a_raw) and abs(a_raw) > 0.5
        vy = float(np.dot(tau, dy - 0.5 * a * tau ** 2) / np.dot(tau, tau))
        vz = float(np.dot(tau, z - BALL_Z0 + 0.5 * G * tau ** 2) / np.dot(tau, tau))

        return {
            't0': float(t0), 't_hit': float(t0 + tau_hit), 'vx': float(vx), 'vy': float(vy),
            'vz': vz, 'a': float(a), 'model': 'curve' if curve else 'straight',
            'y_goal': float(BALL_Y0 + vy * tau_hit + 0.5 * a * tau_hit ** 2),
            'z_goal': float(BALL_Z0 + vz * tau_hit - 0.5 * G * tau_hit ** 2),
            'n': len(tau),
        }


# ---------------------------------------------------------------- planner
def predict_slide(slide_now, slide_vel, target, t_rem, plant_factory=KeeperPlant):
    """Slide position after t_rem s of driving towards `target` (KeeperPlant from goalkeeper_common)."""
    if t_rem <= 0.0:
        return float(slide_now)
    plant = plant_factory()
    plant.x, plant.v = float(slide_now), float(slide_vel)
    plant.advance(target, t_rem, sub=0.004)
    return float(plant.x)


class InterceptPlanner:
    def __init__(self, dive_lead=0.35, enable_dive=True, plant_factory=KeeperPlant, cover_margin=0.20):
        self.dive_lead = dive_lead
        self.enable_dive = enable_dive
        self.plant_factory = plant_factory
        # Planning asks for more than "touches the ball": the ball centre has to be
        # cover_margin - BALL_RADIUS (~9 cm) inside the keeper outline. Without it the smallest
        # "just covering" tilt was chosen; in Gazebo balls overlapping the panel by 4-6 cm were
        # only deflected and still went in (4 of 6 goals).
        self.need = BALL_RADIUS - cover_margin
        self._tilts = np.linspace(-TILT_LIMIT, TILT_LIMIT, 41)

    def best_tilt(self, y_goal, z_goal, slide_at_hit):
        """Smallest tilt that covers the ball with margin; if none does, the one that gets closest."""
        if keeper_clearance(y_goal, z_goal, slide_at_hit, 0.0) <= self.need:
            return 0.0
        best, best_key = 0.0, None
        for th in self._tilts:
            d = keeper_clearance(y_goal, z_goal, slide_at_hit, th)
            key = (max(d - self.need, 0.0), abs(th))
            if best_key is None or key < best_key:
                best, best_key = float(th), key
        return best

    def command(self, est, slide_now, slide_vel, t_now, slide_target=None):
        """-> (slide_target, tilt_target, slide_at_hit).

        slide_target=None: the planner drives the slide to the predicted landing point.
        Otherwise another node (e.g. the RL policy) owns the slide and only the tilt is planned
        around the target that node commanded."""
        if slide_target is None:
            slide_target = float(np.clip(est['y_goal'], -SLIDE_LIMIT, SLIDE_LIMIT))
        t_rem = est['t_hit'] - t_now
        if not self.enable_dive or t_rem > self.dive_lead:
            return slide_target, 0.0, None
        slide_at_hit = predict_slide(slide_now, slide_vel, slide_target, t_rem, self.plant_factory)
        return slide_target, self.best_tilt(est['y_goal'], est['z_goal'], slide_at_hit), slide_at_hit
