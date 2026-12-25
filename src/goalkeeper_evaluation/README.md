# Goalkeeper Evaluation

Run the GRU, PPO, or known-target baseline on 100 penalties in Gazebo. Each run starts its own simulation with the production keeper nodes and a seeded evaluation shooter. Use the same seed across runs to compare matching shot IDs. Seeds 42 and 43 are reserved for GRU training data and are rejected. [Training dataset](../../dataset/README.md)

## Run a benchmark

From the workspace root, set up the existing model dependencies in `~/mie1075_ws/.venv`, then build and source the ROS 2 Jazzy workspace. [RL dependencies](../goalkeeper_rl/README.md)

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to goalkeeper_evaluation
source install/setup.bash
ros2 run goalkeeper_evaluation evaluation --seed 44 --model gru_model
ros2 run goalkeeper_evaluation evaluation --seed 44 --model rl_model
ros2 run goalkeeper_evaluation oracle --seed 44
```

- `gru_model` uses `goalkeeper_planner/models/gru_300shots_5frames.pt`, the GRU checkpoint for the 300-shot dataset with five input frames. `rl_model` uses the installed `surrogate_v6.zip` and defaults to hybrid slide and tilt. Use `--checkpoint PATH` to select another model or `--rl-control-mode ppo` for PPO-only slide.
- `oracle` sends each intended target to the same controller used by the GRU at kick time. Its goal rate is a reference for the current robot and controller given the sampled target.
- `--gui` opens Gazebo. The default is headless. `--output-dir PATH` changes the results directory from `./evaluation_results`.

## Results

Each run writes `shots.csv` with the sampled target, time, curve, and outcome for each recorded kick. `summary.json` includes the seed, checkpoint path and SHA-256, completion status, and goal rate. `launch.log` captures the simulator output. Interrupted runs preserve the shots already recorded and are marked incomplete.

The evaluator uses Gazebo ball poses and checks for a whole-ball crossing inside the goal opening over 2.3 simulated seconds after each kick. The benchmark labels a scored kick that did not result in a goal as `saved`, which includes keeper stops and off-target shots. The `reason` column records whether the ball crossed outside the opening or never fully crossed the goal line. Incomplete pose coverage can produce an `unscored` result, which is excluded from the goal-rate denominator.
