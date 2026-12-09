import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    sim_pkg = get_package_share_directory('goalkeeper_sim')
    desc_pkg = get_package_share_directory('goalkeeper_description')

    world_file = os.path.join(sim_pkg, 'worlds', 'goalkeeper_world.sdf')
    urdf_file = os.path.join(desc_pkg, 'urdf', 'goalkeeper.urdf')
    models_path = os.path.join(sim_pkg, 'models')

    enable_shooter_arg = DeclareLaunchArgument(
        'enable_shooter',
        default_value='true',
        description='Whether to launch penalty_shooter shooter_node'
    )
    # train (default): unchanged behaviour for the RL env - shooter in manual_mode, Gazebo starts paused.
    # demo: shooter shoots automatically, Gazebo runs, camera.py + interceptor (prediction + side dive).
    mode_arg = DeclareLaunchArgument(
        'mode', default_value='train', description='train | demo')
    dive_only_arg = DeclareLaunchArgument(
        'dive_only', default_value='false',
        description='demo: interceptor drives only the tilt (slide comes from another node, e.g. an RL policy)')
    is_demo = PythonExpression(["'", LaunchConfiguration('mode'), "' == 'demo'"])

    set_env_vars = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.pathsep.join(filter(None, [models_path, os.environ.get('GZ_SIM_RESOURCE_PATH', '')]))
    )

    with open(urdf_file, 'r') as infp:
        robot_description_content = infp.read()

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_content, 'use_sim_time': True}]
    )

    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        # demo: '-r' starts the simulation right away
        launch_arguments={'gz_args': PythonExpression([
            "'-r \"", world_file, "\"' if '", LaunchConfiguration('mode'), "' == 'demo' else '\"",
            world_file, "\"'"])}.items()
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'goalkeeper_robot',
            '-x', '10.0', '-y', '0.0', '-z', '0.0'
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/goalkeeper_world/wrench@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench',
            '/world/goalkeeper_world/remove@ros_gz_interfaces/srv/DeleteEntity',
            '/world/goalkeeper_world/create@ros_gz_interfaces/srv/SpawnEntity',
            '/world/goalkeeper_world/wrench/persistent@ros_gz_interfaces/msg/EntityWrench]gz.msgs.EntityWrench',
            '/world/goalkeeper_world/wrench/clear@ros_gz_interfaces/msg/Entity]gz.msgs.Entity',

            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/model/soccer_ball/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose',

            '/world/goalkeeper_world/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',

            '/model/goalkeeper_robot/joint_trajectory'
            '@trajectory_msgs/msg/JointTrajectory]'
            'gz.msgs.JointTrajectory',
        ],
        output='screen'
    )

    # Added: slide/tilt joint states (position + velocity) for camera.py and the interceptor
    joint_state_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='joint_state_bridge',
        arguments=['/world/goalkeeper_world/model/goalkeeper_robot/joint_state'
                   '@sensor_msgs/msg/JointState[gz.msgs.Model'],
        remappings=[('/world/goalkeeper_world/model/goalkeeper_robot/joint_state', '/joint_states')],
        output='screen'
    )

    camera_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=['/goalkeeper/camera/image'],
        output='screen'
    )

    depth_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        arguments=['/goalkeeper/camera/depth_image'],
        output='screen'
    )

    penalty_shooter = Node(
        package='penalty_shooter',
        executable='shooter_node',
        output='screen',
        parameters=[{'use_sim_time': True,
                     'manual_mode': PythonExpression(["'", LaunchConfiguration('mode'), "' != 'demo'"]),
                     'kick_delay': 1.0}],
        condition=IfCondition(LaunchConfiguration('enable_shooter')),
    )

    goalkeeper_control = Node(
        package='goalkeeper_control',
        executable='control_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    camera_viewer = Node(
        package='goalkeeper_planner',
        executable='camera_viewer',
        output='screen',
        parameters=[{
            'use_sim_time': True
        }]
    )

    # Added (demo): 3D ball position from RGB-D, then trajectory prediction + slide/dive
    camera = Node(
        package='goalkeeper_planner',
        executable='camera',
        output='screen',
        parameters=[{'use_sim_time': True, 'show_image': False}],
        condition=IfCondition(is_demo),
    )

    interceptor = Node(
        package='goalkeeper_planner',
        executable='interceptor',
        output='screen',
        parameters=[{'use_sim_time': True,
                     'control_slide': PythonExpression(["'", LaunchConfiguration('dive_only'), "' != 'true'"])}],
        condition=IfCondition(is_demo),
    )

    return LaunchDescription([
        enable_shooter_arg,
        mode_arg,
        dive_only_arg,
        set_env_vars,
        gz_sim_launch,
        robot_state_publisher_node,
        spawn_robot,
        bridge,
        joint_state_bridge,
        camera_bridge,
        depth_bridge,
        penalty_shooter,
        goalkeeper_control,
        camera_viewer,
        camera,
        interceptor,
    ])
