"""Start the standalone Gazebo session for the goalkeeper RL package."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, Shutdown,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, LaunchConfiguration, NotEqualsSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from goalkeeper_rl.topics import BALL_POSE_TOPIC, TRAJECTORY_TOPIC


def generate_launch_description():
    sim_share = Path(get_package_share_directory('goalkeeper_sim'))
    desc_share = Path(get_package_share_directory('goalkeeper_description'))
    rl_share = Path(get_package_share_directory('goalkeeper_rl'))
    gz_share = Path(get_package_share_directory('ros_gz_sim'))
    python_path = Path.home() / 'mie1075_ws' / '.venv' / 'bin' / 'python'
    world_file = sim_share / 'worlds' / 'goalkeeper_world.sdf'
    robot_description = (desc_share / 'urdf' / 'goalkeeper.urdf').read_text()
    world = '/world/goalkeeper_world'
    joint_state = f'{world}/model/goalkeeper_robot/joint_state'
    sim_time = {'use_sim_time': True}
    mode = LaunchConfiguration('control_mode')
    hybrid = EqualsSubstitution(mode, 'hybrid')
    manual = EqualsSubstitution(mode, 'manual')
    inference = NotEqualsSubstitution(mode, 'manual')

    return LaunchDescription([
        DeclareLaunchArgument('gazebo_args', default_value='', description='Extra Gazebo flags'),
        DeclareLaunchArgument('show_camera', default_value='false', description='Show the RL camera window'),
        DeclareLaunchArgument('control_mode', default_value='hybrid', choices=['ppo', 'hybrid', 'manual'],
                              description='PPO slide only, PPO slide with classical tilt, or manual commands'),
        DeclareLaunchArgument('python_executable', default_value=str(python_path),
                              description='Python interpreter with Gymnasium and Stable-Baselines3'),
        DeclareLaunchArgument('model_path', default_value=str(rl_share / 'models' / 'surrogate_v6.zip'),
                              description='Stable-Baselines3 PPO checkpoint'),
        DeclareLaunchArgument('shots', default_value='0',
                              description='Number of shots to process, or 0 to keep running'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', str(sim_share / 'models')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz_share / 'launch' / 'gz_sim.launch.py')),
            launch_arguments={
                'gz_args': ['-r ', LaunchConfiguration('gazebo_args'), f' "{world_file}"'],
                'on_exit_shutdown': 'true',
            }.items(),
        ),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            parameters=[sim_time, {'robot_description': robot_description}],
        ),
        Node(
            package='ros_gz_sim', executable='create',
            arguments=['-world', 'goalkeeper_world', '-topic', 'robot_description',
                       '-name', 'goalkeeper_robot', '-x', '10.0'],
        ),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='rl_sim_bridge',
            arguments=[
                f'{world}/remove@ros_gz_interfaces/srv/DeleteEntity',
                f'{world}/create@ros_gz_interfaces/srv/SpawnEntity',
                f'{world}/wrench@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench',
                f'{world}/wrench/persistent@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench',
                f'{world}/wrench/clear@ros_gz_interfaces/msg/Entity]gz.msgs.Entity',
                f'{BALL_POSE_TOPIC}@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',
                f'{joint_state}@sensor_msgs/msg/JointState[gz.msgs.Model',
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                f'{TRAJECTORY_TOPIC}@trajectory_msgs/msg/JointTrajectory]gz.msgs.JointTrajectory',
            ],
            remappings=[(joint_state, '/joint_states')],
        ),
        Node(
            package='ros_gz_image', executable='image_bridge', name='rl_rgb_bridge',
            arguments=['/goalkeeper/camera/image'],
        ),
        Node(
            package='ros_gz_image', executable='image_bridge', name='rl_depth_bridge',
            arguments=['/goalkeeper/camera/depth_image'],
        ),
        Node(
            package='penalty_shooter', executable='shooter_node', condition=IfCondition(inference),
            parameters=[sim_time], output='screen',
        ),
        Node(
            package='goalkeeper_rl', executable='rl_shooter', condition=IfCondition(manual),
            parameters=[sim_time], output='screen',
        ),
        Node(package='goalkeeper_rl', executable='rl_control', parameters=[sim_time], output='screen'),
        Node(
            package='goalkeeper_rl', executable='rl_camera', output='screen',
            parameters=[sim_time, {
                'show_image': ParameterValue(LaunchConfiguration('show_camera'), value_type=bool),
            }],
        ),
        Node(
            package='goalkeeper_rl', executable='rl_interceptor', condition=IfCondition(hybrid),
            parameters=[sim_time, {'control_slide': False}], output='screen',
        ),
        ExecuteProcess(
            name='rl_policy', condition=IfCondition(inference),
            cmd=[LaunchConfiguration('python_executable'), '-u', '-m', 'goalkeeper_rl.policy_runner',
                 '--model-path', LaunchConfiguration('model_path'), '--shots', LaunchConfiguration('shots'),
                 '--external-tilt', hybrid],
            output='screen', on_exit=Shutdown(reason='RL policy runner exited'),
        ),
    ])
