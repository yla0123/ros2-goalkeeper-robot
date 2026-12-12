"""Gazebo-Env (v5): 1 Episode = 1 Schuss, synchronisiert ueber den Penalty-Shooter-Service.

Aenderungen gegenueber v4:
  * Env loest den Schuss selbst aus (/goalkeeper_rl/shoot) und bekommt Schussdaten
    (/goalkeeper_rl/shot_info) -> keine unsynchronisierten Episoden mehr.
  * Episode endet exakt, wenn der Ball die Torebene erreicht (Flugzeit aus shot_info).
  * Action 1D: absolute Zielposition des Schlittens. Tilt bleibt auf 0.
  * Observation/Reward kommen aus goalkeeper_common (identisch zum Surrogat).
  * Zeit ueber Node-Clock (optional Sim-Zeit: GK_USE_SIM_TIME=1).

Umgebungsvariablen:
  GK_USE_SIM_TIME=1   Sim-Zeit statt Wall-Zeit (setzt voraus, dass /clock gebridged ist)
  (v6) Observation, Reward und Auswertung benutzen die ECHTE Schlittenposition aus /joint_states.
  GK_DETECTOR=depth|hsv   Ballerkennung (Standard: Tiefen-Vordergrund)
  GK_OBS_SOURCE=projected   Ballpose statt Kamera (Diagnose)
  GK_LOG_OBS=/pfad/obs_log.csv   schreibt Obs + Ballpose pro Step (fuer check_camera_model.py)
"""

import os
import time

import gymnasium as gym
from gymnasium import spaces
import numpy as np
import rclpy
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from goalkeeper_rl.gazebo_io import GazeboKeeperIO
from goalkeeper_rl.goalkeeper_common import (
    GOAL_X, OBS_DIM, SLIDE_LIMIT, SLIDE_VMAX, STEP_DT, ObsBuilder, RewardFn, judge,
)
from goalkeeper_rl.topics import SHOOT_SERVICE, SHOT_INFO_TOPIC


class _RLBridgeNode(GazeboKeeperIO):
    def __init__(self, use_sim_time=False, external_tilt=False):
        super().__init__('goalkeeper_rl_bridge', use_sim_time=use_sim_time, external_tilt=external_tilt)
        self.shot = None
        self.shot_rx_time = 0.0
        self.create_subscription(Float64MultiArray, SHOT_INFO_TOPIC, self._on_shot_info, 10)
        self._shoot_cli = self.create_client(Trigger, SHOOT_SERVICE)

    def wait_clock(self, duration):
        t_end = self.now_s() + duration
        if not self.spin_until(lambda: self.now_s() >= t_end, max(5.0, duration * 20.0)):
            raise RuntimeError('The node clock did not advance. Check that Gazebo is running.')

    def spin_until(self, pred, timeout_wall):
        t_end = time.monotonic() + timeout_wall
        while time.monotonic() < t_end:
            if pred():
                return True
            rclpy.spin_once(self, timeout_sec=0.01)
        return pred()

    def _on_shot_info(self, msg: Float64MultiArray):
        d = list(msg.data)
        if len(d) < 5:
            return
        self.shot = {'id': int(d[0]), 'target_y': d[1], 'target_z': d[2], 'T': d[3], 'curve': d[4]}
        self.shot_rx_time = self.now_s()

    def wait_for_gazebo(self):
        def ready():
            return (self.now_s() > 0.0 and self.real_hist and self.track
                    and self.observation_source_ready()
                    and self.slide_pub.get_subscription_count() > 0
                    and self._shoot_cli.service_is_ready())

        if not self.spin_until(ready, timeout_wall=45.0):
            raise RuntimeError('RL simulation is not ready. Check the clock, camera, joint states, '
                               'ball pose, shooter, and rl_control in rl_sim.launch.py.')

    def wait_keeper_centered(self, timeout_sim=4.0):
        t0 = self.now_s()
        wall_end = time.monotonic() + 20.0
        last_pub = t0
        while time.monotonic() < wall_end and self.now_s() < t0 + timeout_sim:
            if self.now_s() - last_pub > 0.25:
                self.reset_keeper()
                last_pub = self.now_s()
            if abs(self.real_slide) <= 0.10 and abs(self.real_tilt) <= 0.10 and self.now_s() - t0 > 0.1:
                return
            rclpy.spin_once(self, timeout_sec=0.01)
        raise RuntimeError('Keeper could not center. Check the RL controller and Gazebo joint feedback.')

    def request_shot(self):
        if not self._shoot_cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f'{SHOOT_SERVICE} is unavailable. Start the RL simulation launch.')
        future = self._shoot_cli.call_async(Trigger.Request())
        if not self.spin_until(future.done, timeout_wall=5.0):
            self._shoot_cli.remove_pending_request(future)
            raise RuntimeError(f'Timed out waiting for {SHOOT_SERVICE}')
        response = future.result()
        if not response.success:
            raise RuntimeError(f'{SHOOT_SERVICE}: {response.message}')

    def estimate_y_goal(self, fallback):
        """y des Balls an der Torebene aus der gemessenen Bahn (Polynom ueber die letzten Meter).
        Fallback: das vom Shooter berechnete Ziel."""
        pts = [p for p in self.track if GOAL_X - 3.5 <= p[1] <= GOAL_X + 0.05]
        if len(pts) < 2:
            return fallback, 'analytic'
        xs = np.array([p[1] for p in pts])
        ys = np.array([p[2] for p in pts])
        if np.ptp(xs) < 0.3:
            return fallback, 'analytic'
        deg = 2 if len(pts) >= 6 else 1
        try:
            y = float(np.polyval(np.polyfit(xs, ys, deg), GOAL_X))
        except Exception:
            return fallback, 'analytic'
        if not np.isfinite(y) or abs(y - fallback) > 2.0:
            return fallback, 'analytic'
        return y, 'measured'


class GoalkeeperRLEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, step_dt=STEP_DT, max_steps=25, catch_radius_y=0.40, slide_vmax=None,
                 reward_fn=None, *, use_sim_time=None, external_tilt=None):
        super().__init__()
        self.step_dt = float(step_dt)
        self.max_steps = int(max_steps)
        self.catch = float(catch_radius_y)
        self.vmax = float(slide_vmax if slide_vmax is not None else os.environ.get('GK_SLIDE_VMAX', SLIDE_VMAX))
        self.reward_fn = reward_fn or RewardFn(catch_radius=self.catch)
        if not rclpy.ok():
            rclpy.init()
        if use_sim_time is None:
            use_sim_time = os.environ.get('GK_USE_SIM_TIME', '0') == '1'
        if external_tilt is None:
            external_tilt = os.environ.get('GK_TILT_EXTERNAL', '0') == '1'
        self._node = _RLBridgeNode(use_sim_time=use_sim_time, external_tilt=external_tilt)
        self.action_space = spaces.Box(-1.0, 1.0, shape=(1,), dtype=np.float32)
        self.observation_space = spaces.Box(-5.0, 5.0, shape=(OBS_DIM,), dtype=np.float32)
        self.builder = ObsBuilder()
        self._last_id = -1
        self._episode = 0
        self._step_count = 0
        self._a_prev = 0.0
        self._t_kick = 0.0
        self._el_prev = 0.0
        self._shot = None
        self._log = None
        log_path = os.environ.get('GK_LOG_OBS', '').strip()
        if log_path:
            self._log = open(log_path, 'w')
            self._log.write('episode,step,elapsed,bx,by,bz,slide,nx,ny,nr,vis,real_slide\n')

    # ------------------------------------------------------------------
    def _log_row(self, elapsed, det):
        if self._log is None:
            return
        b = self._node.track[-1] if self._node.track else (0, float('nan'), float('nan'), float('nan'))
        self._log.write(f"{self._episode},{self._step_count},{elapsed:.4f},{b[1]:.4f},{b[2]:.4f},{b[3]:.4f},"
                        f"{self._node.slide_pos:.4f},{det[0]:.5f},{det[1]:.5f},{det[2]:.5f},{int(det[3])},{self._node.real_slide:.4f}\n")
        self._log.flush()

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        n = self._node
        self._episode += 1
        self._step_count = 0
        self._a_prev = 0.0
        self.builder.reset()
        n.wait_for_gazebo()
        n.reset_keeper()
        n.track.clear()
        n.wait_keeper_centered()
        if n.shot is not None:
            self._last_id = n.shot['id']

        got = False
        for _attempt in range(2):
            n.request_shot()
            got = n.spin_until(lambda: n.shot is not None and n.shot['id'] > self._last_id, timeout_wall=10.0)
            if got:
                break
        if not got:
            raise RuntimeError(f'No new shot received on {SHOT_INFO_TOPIC}. Check the RL shooter log.')

        self._shot = dict(n.shot)
        self._last_id = self._shot['id']
        self._t_kick = n.shot_rx_time
        self._el_prev = 0.0
        n.track.clear()   # nur Bahn dieses Schusses
        n.capture_reference(n.shot_rx_time - 0.08)

        det = n.detect()
        n.slide_pos = n.real_slide
        obs = self.builder.build(det, n.real_slide, 0.0)
        self._log_row(0.0, det)
        return obs, {'target_y': self._shot['target_y']}

    def step(self, action):
        n = self._node
        a = float(np.clip(np.asarray(action, dtype=np.float32).reshape(-1)[0], -1.0, 1.0))
        self._step_count += 1
        s_prev = n.real_slide                      # echte Position (Chassis) vor dem Schritt

        n.publish_slide(a * SLIDE_LIMIT)
        n.wait_clock(self.step_dt)

        elapsed = n.now_s() - self._t_kick
        n.slide_pos = n.real_slide                 # echte Position nach dem Schritt

        T = self._shot['T']
        y_shape = self._shot['target_y']          # Privileged Info NUR fuer den Reward
        outcome, dist = None, None
        info = {'outcome': 'in_flight', 'slide_pos': n.slide_pos, 'tilt_pos': n.real_tilt}
        terminated = elapsed >= T
        if terminated:
            s_eval = n.real_at(self._t_kick + T)      # echter Schlitten, wenn der Ball die Torebene erreicht
            y_meas, src = n.estimate_y_goal(y_shape)
            outcome, dist = judge(y_meas, s_eval, self.catch)
            info.update(outcome=outcome, dist=dist, s_eval=s_eval, y_goal=y_meas, y_source=src,
                        target_y=y_shape, y_err=y_meas - y_shape)
        truncated = (not terminated) and self._step_count >= self.max_steps
        if truncated:
            info['outcome'] = 'timeout'

        reward = self.reward_fn(y_shape, s_prev, n.slide_pos, self._a_prev, a, outcome, dist)
        self._a_prev = a
        self._el_prev = elapsed

        det = n.detect()
        obs = self.builder.build(det, n.real_slide, min(elapsed, 1.0))
        self._log_row(elapsed, det)
        return obs, float(reward), terminated, truncated, info

    def wait_after_shot(self):
        """Let Gazebo resolve the ball's motion after it reaches the keeper."""
        self._node.wait_clock(0.8)

    def close(self):
        if self._log is not None:
            self._log.close()
        try:
            self._node.destroy_node()
        except Exception:
            pass
