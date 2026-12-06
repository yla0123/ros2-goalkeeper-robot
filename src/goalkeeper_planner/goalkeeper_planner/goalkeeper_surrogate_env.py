"""Schneller Ersatz-Env (reines NumPy, kein ROS/Gazebo) - v6.

1 Episode = 1 Schuss. Ball: analytische Flugbahn (wie penalty_shooter).
Schlitten: PD-geregelte Masse (KeeperPlant, an die Messung in Gazebo angefittet) - die Observation und die
Auswertung benutzen die ECHTE Schlittenposition. Kamera: Pinhole-Modell, sitzt auf dem Schlitten (Position
zum Aufnahmezeitpunkt), Bildlatenz, Rauschen und Ausfaelle wie in Gazebo gemessen.
"""
import numpy as np
import gymnasium as gym
from gymnasium import spaces

from goalkeeper_planner.goalkeeper_common import (
    CameraModel, ObsBuilder, RewardFn, KeeperPlant, SLIDE_LIMIT, STEP_DT, OBS_DIM,
    PLANT_MASS, PLANT_FRIC, sample_shot, judge, randomized_camera,
)


class GoalkeeperSurrogateEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, step_dt=STEP_DT, catch_radius_y=0.40, camera=None, curve_prob=0.7,
                 latency_s=0.06, jitter_s=0.025, noise_xy=0.012, noise_r=0.025, dropout=0.02, noise=True,
                 randomize=True, max_steps=25, reward_fn=None):
        super().__init__()
        self.step_dt = float(step_dt)
        self.catch = float(catch_radius_y)
        self.base_cam = camera or CameraModel()
        self.cam = self.base_cam
        self.curve_prob = curve_prob
        self.base_latency = latency_s
        self.jitter_s = jitter_s            # Bildalter schwankt pro Schritt (20-Hz-Kamera, 60-ms-Schritte)
        self.latency_s = latency_s
        self.noise_xy0, self.noise_r0 = noise_xy, noise_r
        self.noise_xy, self.noise_r = noise_xy, noise_r
        self.noise = noise
        self.dropout = dropout
        self.randomize = randomize
        self.max_steps = int(max_steps)
        self.reward_fn = reward_fn or RewardFn(catch_radius=self.catch)
        self.plant = KeeperPlant()
        self.action_space = spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        self.observation_space = spaces.Box(-5.0, 5.0, shape=(OBS_DIM,), dtype=np.float32)
        self.builder = ObsBuilder()
        self._rng = np.random.default_rng()
        self.last_det = (0.0, 0.0, 0.0, False)
        self.s = 0.0
        self.s_cam = 0.0

    # ------------------------------------------------------------------
    def _cam_y(self, t):
        """Schlittenposition (= Kameraposition) zum Zeitpunkt t (lineare Interpolation der Schrittgrenzen)."""
        return float(np.interp(t, self._t_hist, self._s_hist))

    def _detect(self):
        lat = self.latency_s + (float(self._rng.uniform(-self.jitter_s, self.jitter_s)) if self.noise else 0.0)
        t_img = max(0.0, self.t - lat)                      # Bild ist ca. latency_s alt
        ball = self.shot.ball_pos(t_img)
        self.s_cam = self._cam_y(t_img)
        nx, ny, nr, vis = self.cam.project(ball, self.s_cam)
        if vis and self.noise:
            nx += self._rng.normal(0.0, self.noise_xy)
            ny += self._rng.normal(0.0, self.noise_xy)
            nr *= 1.0 + self._rng.normal(0.0, self.noise_r)
        if vis and self.dropout > 0 and self._rng.random() < self.dropout:
            nx, ny, nr, vis = 0.0, 0.0, 0.0, False
        self.last_det = (float(nx), float(ny), float(nr), bool(vis))
        return self.last_det

    def _obs(self):
        return self.builder.build(self._detect(), self.s, self.t)

    # ------------------------------------------------------------------
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        r = self._rng
        self.shot = sample_shot(r, self.curve_prob)
        if self.randomize:
            self.cam = randomized_camera(self.base_cam, r)
            self.latency_s = float(r.uniform(self.base_latency - 0.01, self.base_latency + 0.015))
            self.noise_xy = self.noise_xy0 * float(r.uniform(0.5, 1.5))
            self.noise_r = self.noise_r0 * float(r.uniform(0.5, 1.5))
            self.plant = KeeperPlant(mass=PLANT_MASS * float(r.uniform(0.9, 1.1)),
                                     fric=float(r.uniform(0.6, 1.4)) * PLANT_FRIC)
        else:
            self.cam = self.base_cam
            self.latency_s = self.base_latency
            self.noise_xy, self.noise_r = self.noise_xy0, self.noise_r0
            self.plant = KeeperPlant()
        self.plant.reset()
        self.s = 0.0
        self.t = 0.0
        self.k = 0
        self.a_prev = 0.0
        self._t_hist = [0.0]
        self._s_hist = [0.0]
        self.builder.reset()
        return self._obs(), {"y_goal": self.shot.y_goal}

    def step(self, action):
        a = float(np.clip(np.asarray(action, dtype=np.float32).reshape(-1)[0], -1.0, 1.0))
        s_prev, t_prev = self.s, self.t
        xs = self.plant.advance(a * SLIDE_LIMIT, self.step_dt)
        n = len(xs)
        self.t += self.step_dt
        self.k += 1
        self.s = self.plant.x
        self._t_hist.append(self.t)
        self._s_hist.append(self.s)

        outcome, dist = None, None
        terminated = self.t >= self.shot.flight_time - 1e-9
        info = {"outcome": "in_flight", "slide_pos": self.s, "y_goal": self.shot.y_goal}
        if terminated:
            tt = np.concatenate([[t_prev], t_prev + self.step_dt * (np.arange(1, n + 1) / n)])
            xx = np.concatenate([[s_prev], xs])
            s_eval = float(np.interp(self.shot.flight_time, tt, xx))
            outcome, dist = judge(self.shot.y_goal, s_eval, self.catch)
            info.update(outcome=outcome, dist=dist, s_eval=s_eval)
        truncated = (not terminated) and self.k >= self.max_steps

        reward = self.reward_fn(self.shot.y_goal, s_prev, self.s, self.a_prev, a, outcome, dist)
        self.a_prev = a
        return self._obs(), reward, terminated, truncated, info
