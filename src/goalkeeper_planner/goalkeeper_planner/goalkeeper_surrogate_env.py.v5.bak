"""Schneller Ersatz-Env (reines NumPy, kein ROS/Gazebo).

1 Episode = 1 Schuss. Ball: analytische Flugbahn (wie penalty_shooter),
Keeper: kinematisch mit max. Geschwindigkeit, Wahrnehmung: Pinhole-Kamera + Rauschen + Latenz.
"""
import numpy as np
import gymnasium as gym
from gymnasium import spaces

from goalkeeper_planner.goalkeeper_common import (
    CameraModel, ObsBuilder, RewardFn, SLIDE_LIMIT, SLIDE_VMAX, STEP_DT, OBS_DIM,
    sample_shot, keeper_move, interp_keeper, judge, randomized_camera,
)


class GoalkeeperSurrogateEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, step_dt=STEP_DT, catch_radius_y=0.40, slide_vmax=SLIDE_VMAX,
                 camera=None, curve_prob=0.7, latency_s=0.06, noise=True,
                 dropout=0.02, randomize=True, max_steps=25, reward_fn=None):
        super().__init__()
        self.step_dt = float(step_dt)
        self.catch = float(catch_radius_y)
        self.vmax = float(slide_vmax)
        self.base_cam = camera or CameraModel()
        self.cam = self.base_cam
        self.curve_prob = curve_prob
        self.latency_s = latency_s
        self.noise = noise
        self.dropout = dropout
        self.randomize = randomize
        self.max_steps = int(max_steps)
        self.reward_fn = reward_fn or RewardFn(catch_radius=self.catch)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        self.observation_space = spaces.Box(-5.0, 5.0, shape=(OBS_DIM,), dtype=np.float32)
        self.builder = ObsBuilder()
        self._rng = np.random.default_rng()
        self.last_det = (0.0, 0.0, 0.0, False)

    # ------------------------------------------------------------------
    def _detect(self):
        t_obs = max(0.0, self.t - self.latency_s)
        ball = self.shot.ball_pos(t_obs)
        nx, ny, nr, vis = self.cam.project(ball, self.s)
        if vis and self.noise:
            nx += self._rng.normal(0.0, 0.01)
            ny += self._rng.normal(0.0, 0.01)
            nr *= 1.0 + self._rng.normal(0.0, 0.05)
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
        self.shot = sample_shot(self._rng, self.curve_prob)
        self.cam = randomized_camera(self.base_cam, self._rng) if self.randomize else self.base_cam
        self.s = 0.0
        self.t = 0.0
        self.k = 0
        self.a_prev = 0.0
        self.builder.reset()
        return self._obs(), {"y_goal": self.shot.y_goal}

    def step(self, action):
        a = float(np.clip(np.asarray(action, dtype=np.float32).reshape(-1)[0], -1.0, 1.0))
        s_prev, t_prev = self.s, self.t
        self.s = keeper_move(self.s, a * SLIDE_LIMIT, self.step_dt, self.vmax)
        self.t += self.step_dt
        self.k += 1

        outcome, dist = None, None
        terminated = self.t >= self.shot.flight_time - 1e-9
        info = {"outcome": "in_flight", "slide_pos": self.s, "y_goal": self.shot.y_goal}
        if terminated:
            s_eval = interp_keeper(s_prev, self.s, t_prev, self.t, self.shot.flight_time)
            outcome, dist = judge(self.shot.y_goal, s_eval, self.catch)
            info.update(outcome=outcome, dist=dist, s_eval=s_eval)
        truncated = (not terminated) and self.k >= self.max_steps

        reward = self.reward_fn(self.shot.y_goal, s_prev, self.s, self.a_prev, a, outcome, dist)
        self.a_prev = a
        return self._obs(), reward, terminated, truncated, info
