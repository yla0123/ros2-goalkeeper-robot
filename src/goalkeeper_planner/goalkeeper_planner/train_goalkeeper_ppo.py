from pathlib import Path
import subprocess
import time
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from goalkeeper_planner.goalkeeper_rl_env import GoalkeeperRLEnv


def start_penalty_shooter() -> subprocess.Popen:
    cmd = (
        "source /opt/ros/jazzy/setup.bash && "
        "source ~/mie1075_ws/install/setup.bash && "
        "ros2 run penalty_shooter shooter_node --ros-args -p use_sim_time:=true"
    )
    return subprocess.Popen(
        ["bash", "-lc", cmd],
        start_new_session=True,
    )


def stop_penalty_shooter(proc: subprocess.Popen | None):
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=3.0)
    except Exception:
        try:
            proc.kill()
        except Exception:
            pass


def main():
    out_dir = Path.home() / 'mie1075_ws' / 'rl_models_v4'
    out_dir.mkdir(parents=True, exist_ok=True)

    shooter_proc = start_penalty_shooter()
    time.sleep(1.0)

    env = GoalkeeperRLEnv(step_dt=0.06, max_steps=25)
    checkpoint_cb = CheckpointCallback(
        save_freq=5000,
        save_path=str(out_dir),
        name_prefix='goalkeeper_ppo_v5',
    )

    model = PPO(
        'MlpPolicy',
        env,
        verbose=1,
        learning_rate=3e-4,
        n_steps=256,
        batch_size=64,
        n_epochs=10,
        gamma=0.98,
        device='cpu',
    )

    try:
        model.learn(total_timesteps=50000, callback=checkpoint_cb)
        model.save(str(out_dir / 'goalkeeper_ppo_v4_final'))
    finally:
        env.close()
        stop_penalty_shooter(shooter_proc)


if __name__ == '__main__':
    main()
