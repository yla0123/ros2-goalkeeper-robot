"""Run the production keeper stack with an evaluation-owned shooter."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
    Shutdown,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _configure(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    mode = argument('mode')
    seed = int(argument('random_seed'))
    shot_count = int(argument('shot_count'))
    headless = argument('headless') == 'true'
    if not 0 <= seed < 2**63:
        raise ValueError('random_seed must be a nonnegative 64-bit integer')
    if seed in (42, 43):
        raise ValueError(f'Seed {seed} was used for training data. Choose a different seed.')
    if shot_count < 1:
        raise ValueError('shot_count must be positive')

    sim_share = Path(get_package_share_directory('goalkeeper_sim'))
    workspace = Path.home() / 'mie1075_ws'
    planner_source = workspace / 'src' / 'goalkeeper_planner'
    source = sim_share / 'launch' / ('rl_sim.launch.py' if mode == 'rl' else 'gru_sim.launch.py')
    original = PythonLaunchDescriptionSource(str(source)).get_launch_description(context)
    original_nodes = [action for action in original.entities if isinstance(action, Node)]
    common_packages = {'robot_state_publisher', 'ros_gz_sim', 'ros_gz_bridge', 'ros_gz_image'}
    nodes = [action for action in original_nodes if action.node_package in common_packages]
    if not nodes:
        raise RuntimeError(f'No simulation support nodes were found in {source}')

    sim_time = {'use_sim_time': True}
    world_file = sim_share / 'worlds' / 'goalkeeper_world.sdf'
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    gazebo_flags = '-r -s --headless-rendering' if headless else '-r'
    # Keep the production resource paths, while starting the world unpaused for the evaluator.
    actions = [action for action in original.entities
               if isinstance(action, (SetEnvironmentVariable, AppendEnvironmentVariable))]
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': f'{gazebo_flags} "{world_file}"',
            'on_exit_shutdown': 'true',
        }.items(),
    ))
    actions.extend(nodes)

    if mode != 'rl':
        # The RL launch already bridges this topic and the evaluator uses it in all modes.
        joint_state = '/world/goalkeeper_world/model/goalkeeper_robot/joint_state'
        actions.append(Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='evaluation_joint_bridge',
            arguments=[f'{joint_state}@sensor_msgs/msg/JointState[gz.msgs.Model'],
            remappings=[(joint_state, '/joint_states')],
        ))

    if mode != 'oracle':
        python = Path(argument('python_executable')).expanduser().absolute()
        if not python.is_file():
            raise FileNotFoundError(f'Inference Python executable was not found: {python}')
        if argument('model_path'):
            model = Path(argument('model_path')).expanduser().resolve()
        elif mode == 'rl':
            rl_share = Path(get_package_share_directory('goalkeeper_rl'))
            model = rl_share / 'models' / 'surrogate_v6.zip'
        else:
            model = planner_source / 'models' / 'gru_300shots_5frames.pt'
        if not model.is_file():
            raise FileNotFoundError(f'Model checkpoint was not found: {model}')

    if mode == 'rl':
        actions.extend([
            SetLaunchConfiguration('model_path', str(model)),
            SetLaunchConfiguration('python_executable', str(python)),
            # The evaluator shuts down after observing the final shot's outcome.
            SetLaunchConfiguration('shots', '0'),
            SetLaunchConfiguration('show_camera', 'false'),
        ])
        actions.extend(
            action for action in original_nodes
            if action.node_package == 'goalkeeper_rl' and action.node_executable != 'rl_shooter'
        )
        actions.extend(action for action in original.entities
                       if isinstance(action, ExecuteProcess) and not isinstance(action, Node))
    else:
        actions.extend(
            action for action in original_nodes if action.node_package == 'goalkeeper_control'
        )
        if mode == 'gru':
            camera = [
                action for action in original_nodes if action.node_package == 'goalkeeper_planner'
            ]
            if headless:
                actions.append(GroupAction([
                    SetEnvironmentVariable('QT_QPA_PLATFORM', 'offscreen'), *camera,
                ]))
            else:
                actions.extend(camera)
            actions.append(ExecuteProcess(
                name='evaluation_gru',
                cmd=[str(python), '-u', '-m', 'goalkeeper_planner.planner', '--ros-args',
                     '-p', 'use_sim_time:=true', '-p', f'model_path:={model}'],
                output='screen', on_exit=Shutdown(reason='GRU predictor exited'),
            ))

    actions.append(Node(
        package='goalkeeper_evaluation', executable='evaluation_shooter', output='screen',
        parameters=[sim_time, {
            'random_seed': seed, 'shot_count': shot_count, 'oracle': mode == 'oracle',
        }],
    ))
    return actions


def generate_launch_description():
    """Declare evaluation arguments and compose the requested simulation."""
    python = Path.home() / 'mie1075_ws' / '.venv' / 'bin' / 'python'
    return LaunchDescription([
        DeclareLaunchArgument('mode', choices=['gru', 'rl', 'oracle']),
        DeclareLaunchArgument('random_seed', description='Seed for the evaluation shooter'),
        DeclareLaunchArgument('shot_count', default_value='100'),
        DeclareLaunchArgument('model_path', default_value='', description='Checkpoint override'),
        DeclareLaunchArgument('control_mode', default_value='hybrid', choices=['hybrid', 'ppo']),
        DeclareLaunchArgument('headless', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('python_executable', default_value=str(python)),
        OpaqueFunction(function=_configure),
    ])
