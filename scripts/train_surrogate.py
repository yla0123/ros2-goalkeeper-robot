"""PPO-Training im schnellen Surrogat-Env (kein Gazebo noetig).

Start:   python3 train_surrogate.py
Optional: TOTAL_TIMESTEPS=3000000 N_ENVS=16 python3 train_surrogate.py
Ergebnis: ~/mie1075_ws/rl_models_v5/surrogate/surrogate_final.zip
TensorBoard: tensorboard --logdir ~/mie1075_ws/rl_models_v5/surrogate/tb_logs
"""
import os
from collections import deque
from pathlib import Path

from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import BaseCallback, CheckpointCallback
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.utils import get_linear_fn
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from goalkeeper_planner.goalkeeper_surrogate_env import GoalkeeperSurrogateEnv


class SaveRateCallback(BaseCallback):
    """Loggt Save Rate der letzten Schuesse (Policy mit Exploration-Rauschen)."""
    def __init__(self, window=1000, print_every=50_000):
        super().__init__()
        self.buf = deque(maxlen=window)
        self.print_every = print_every
        self._next = print_every

    def _on_step(self):
        for info, done in zip(self.locals["infos"], self.locals["dones"]):
            if done and info.get("outcome") in ("saved", "goal", "missed"):
                self.buf.append(1.0 if info["outcome"] == "saved" else 0.0)
        if len(self.buf) >= 100:
            rate = sum(self.buf) / len(self.buf)
            self.logger.record("rollout/save_rate", rate)
            if self.num_timesteps >= self._next:
                print(f"[{self.num_timesteps:>9d}] Save Rate (letzte {len(self.buf)} Schuesse): {rate*100:5.1f}%", flush=True)
                self._next += self.print_every
        return True


def main():
    out = Path(os.path.expanduser("~/mie1075_ws/rl_models_v5/surrogate"))
    (out / "checkpoints").mkdir(parents=True, exist_ok=True)
    total = int(os.environ.get("TOTAL_TIMESTEPS", "2000000"))
    n_envs = int(os.environ.get("N_ENVS", "16"))

    def make():
        return Monitor(GoalkeeperSurrogateEnv())

    venv = DummyVecEnv([make for _ in range(n_envs)])
    # Nur Reward normalisieren (Obs ist schon skaliert -> kein Stats-File fuer den Einsatz noetig)
    venv = VecNormalize(venv, norm_obs=False, norm_reward=True, gamma=0.98)

    model = PPO(
        "MlpPolicy", venv,
        learning_rate=get_linear_fn(3e-4, 3e-5, 1.0),
        n_steps=128, batch_size=256, n_epochs=10,
        gamma=0.98, gae_lambda=0.95, clip_range=0.2,
        ent_coef=0.003, vf_coef=0.5, max_grad_norm=0.5,
        policy_kwargs=dict(net_arch=dict(pi=[128, 128], vf=[128, 128]), log_std_init=-1.0),
        tensorboard_log=str(out / "tb_logs"), verbose=1, device="cpu",
    )
    cbs = [SaveRateCallback(), CheckpointCallback(save_freq=max(1, 200_000 // n_envs),
                                                  save_path=str(out / "checkpoints"),
                                                  name_prefix="surrogate")]
    try:
        model.learn(total_timesteps=total, callback=cbs, progress_bar=False)
    finally:
        model.save(str(out / "surrogate_final.zip"))
        print("Gespeichert:", out / "surrogate_final.zip")


if __name__ == "__main__":
    main()
