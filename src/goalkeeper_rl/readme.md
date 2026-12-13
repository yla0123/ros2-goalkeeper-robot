# Goalkeeper RL

Train a goalkeeper with Proximal Policy Optimization (PPO) in a Python surrogate, compare it with baseline policies, or run the bundled [v6 checkpoint](models/surrogate_v6.zip) in Gazebo.

## Setup

Run these commands from the workspace root. If needed, create `.venv` with `python3 -m venv --system-site-packages .venv`, then install the training dependencies.

```bash
.venv/bin/python -m pip install 'gymnasium==1.4.0' 'stable-baselines3==2.9.2' tensorboard
```

## Train a policy

Each surrogate episode simulates one penalty, including the ball trajectory, keeper slide, and camera delay and noise. The policy observes the ball detection and its change over time, the keeper’s slide position, and elapsed time. It outputs one absolute slide target. The reward encourages the keeper to get closer to the shot’s lateral target, rewards saves, and penalizes abrupt changes in commands.

Training runs on CPU without ROS or Gazebo. The default run collects 2 million timesteps across 16 environments.

```bash
export PYTHONPATH="$PWD/src/goalkeeper_rl${PYTHONPATH:+:$PYTHONPATH}"
.venv/bin/python src/goalkeeper_rl/scripts/train_surrogate.py
```

For a quick training check, prefix the trainer command with `TOTAL_TIMESTEPS=20000 N_ENVS=4`. All runs use `~/mie1075_ws/rl_models_v5/surrogate/` for output and overwrite `surrogate_final.zip`. Intermediate checkpoints are in `checkpoints/`.

Track the rolling save rate and episode reward in TensorBoard.

```bash
.venv/bin/tensorboard --logdir "$HOME/mie1075_ws/rl_models_v5/surrogate/tb_logs"
```

## Evaluate a checkpoint

In the same terminal, compare the trained checkpoint with an oracle and a classical baseline on the same seeded shots. `N` sets the number of shots per policy. The evaluator reports save rate, a 95% confidence interval, and mean lateral error.

```bash
N=100 .venv/bin/python src/goalkeeper_rl/scripts/eval_surrogate.py \
  "$HOME/mie1075_ws/rl_models_v5/surrogate/surrogate_final.zip"
```

## Run in Gazebo

The [RL launch](../goalkeeper_sim/launch/rl_sim.launch.py) uses ROS 2 Jazzy and selects `~/mie1075_ws/.venv/bin/python` automatically. It starts the automatic penalty shooter and the RL controller. In the default `hybrid` mode, PPO controls slide and a classical interceptor handles tilt.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to goalkeeper_rl
source install/setup.bash
ros2 launch goalkeeper_sim rl_sim.launch.py
```

- The launch loads `surrogate_v6.zip` by default. To test a new model, add `model_path:="$HOME/mie1075_ws/rl_models_v5/surrogate/surrogate_final.zip"`.
- `control_mode:=ppo` keeps the panel upright. `show_camera:=true` opens the camera view.
- `shots:=10` ends the launch after ten processed kicks.

For a Gazebo benchmark, launch with `control_mode:=manual`, then run [`eval_gazebo_3d.py`](scripts/eval_gazebo_3d.py) in a separate terminal with the ROS workspace sourced. The evaluator writes a CSV comparing lateral alignment with whether the ball crossed the keeper plane.

```bash
GK_USE_SIM_TIME=1 N=100 .venv/bin/python src/goalkeeper_rl/scripts/eval_gazebo_3d.py src/goalkeeper_rl/models/surrogate_v6.zip
```
