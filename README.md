# MIE1075 Project: Autonomous Goalkeeper Robot

This project is built for the MIE1075 course and aims to develop a simulation of an autonomous robotic goalkeeper for penalty kicks.

## Environment

The project is developed and tested using the following environment:

- **Operating System:** Ubuntu 24.04 LTS (WSL2)
- **ROS 2:** Jazzy Jalisco
- **Simulator:** Gazebo Harmonic
- **Build System:** `colcon`
- **Languages:** C++ and Python

## Demonstration

![GRU Goalkeeper Demo](src/evaluation_results/demo.gif)

## Package Overview

- **`goalkeeper_description`**  
  Contains the physical description of the goalkeeper robot, including the URDF model, mesh files, RGB-D camera, and joint definitions for lateral sliding and body tilting.

- **`goalkeeper_sim`**  
  Contains the Gazebo world and simulation models, plus separate launch files for the GRU and RL simulations. Both launches set up the ROS–Gazebo bridges.

- **`penalty_shooter`**  
  Contains the ROS 2 node responsible for generating penalty shots with randomized target positions, flight times, launch velocities, and curved trajectories.

- **`goalkeeper_planner`**  
  Detects the ball with the RGB-D camera and feeds a sequence of 3D ball positions into a trained gated recurrent unit (GRU). The GRU predicts where the ball will cross the goal plane and publishes that result for `goalkeeper_control`.

- **`goalkeeper_control`**  
  Receives the GRU planner’s predicted goal-plane crossing on `/goalkeeper/target_position`, chooses slide and tilt targets, and sends joint trajectory commands to Gazebo.

- **`goalkeeper_rl`** trains and evaluates a slide policy with Proximal Policy Optimization (PPO) in a Python surrogate and runs the bundled checkpoint in Gazebo. The RL simulation runs independently of `goalkeeper_planner` and `goalkeeper_control`, using its own camera processing, policy runner, and joint controller. Its hybrid mode adds tilt with a classical interceptor. [RL package guide](src/goalkeeper_rl/README.md)

- **`goalkeeper_evaluation`** runs the GRU, RL, and known-target oracle on 100 seeded penalties per run in Gazebo. It scores each shot from the simulated ball trajectory and writes per-shot CSV results and a JSON summary. Using the same seed gives all three setups the same shots. [Evaluation guide](src/goalkeeper_evaluation/README.md)

## System Components

- Soccer field and goal simulation
- Automated randomized penalty shot generation
- RGB-D camera perception
- Camera image visualization
- Goalkeeper lateral and tilting motion control
- Ball detection, tracking, and 3D position estimation
- GRU goal-plane prediction and interception control
- PPO slide control with optional classical tilt

## Build and Launch

### 1. Open the workspace

```bash
cd ~/mie1075_ws
```

### 2. Source ROS 2

```bash
source /opt/ros/jazzy/setup.bash
```

### 3. Build the workspace

```bash
colcon build --symlink-install
```

### 4. Source the workspace

After the build completes:

```bash
source install/setup.bash
```

### 5. Launch the simulation

By default, both launches start the shared Gazebo world, goalkeeper robot, ROS–Gazebo bridges, and automatic penalty shooter. Run one launch per simulation session. Both use `~/mie1075_ws/.venv/bin/python` for model inference.

#### GRU simulation

```bash
ros2 launch goalkeeper_sim gru_sim.launch.py
```

The RGB-D camera estimates the ball’s 3D position. `goalkeeper_planner` uses the GRU to predict where the ball will cross the goal plane. `goalkeeper_control` takes that prediction and commands the slide and tilt joints. [GRU launch file](src/goalkeeper_sim/launch/gru_sim.launch.py)

#### RL simulation

```bash
ros2 launch goalkeeper_sim rl_sim.launch.py
```

This launch runs the RL stack independently, with the bundled PPO model and its own joint controller. The default `hybrid` mode uses PPO for slide and a classical interceptor for tilt. Add `control_mode:=ppo` to keep the panel upright. [RL launch file](src/goalkeeper_sim/launch/rl_sim.launch.py) · [RL setup and evaluation guide](src/goalkeeper_rl/README.md)

### Rebuilding After Changes

If ROS package configuration, URDF files, launch files, or CMake files are modified, rebuild the workspace:

```bash
cd ~/mie1075_ws
colcon build --symlink-install
source install/setup.bash
```

For Python source changes inside packages built with `--symlink-install`, rebuilding may not always be necessary, but the running node should be restarted before testing the changes.

## Evaluation

All three Gazebo runs used seed `44` and the same 100 penalties. Every shot was scored. [Evaluation setup](src/goalkeeper_evaluation/README.md)

| Setup | Shots | Goals | Saved | Save rate | 
| --- | ---: | ---: | ---: | ---: | 
| GRU (`gru_300shots_5frames.pt`) | 100 | 68 | 32 | 32% | 
| RL hybrid (`surrogate_v6.zip`) | 100 | 16 | 84 | 84% | 
| Oracle | 100 | 15 | 85 | 85% | 

The oracle gives the GRU controller the shooter’s intended target at kick time. RL hybrid uses PPO for slide and a classical interceptor for tilt. On this shot sequence, RL hybrid finished one percentage point below the known-target baseline.

