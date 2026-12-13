"""ROS interfaces shared by the RL nodes and Gazebo bridges."""

SHOOT_SERVICE = '/goalkeeper_rl/shoot'
SHOT_INFO_TOPIC = '/goalkeeper_rl/shot_info'
PENALTY_KICK_TOPIC = '/goalkeeper/shot_info'
BALL_POSITION_TOPIC = '/goalkeeper_rl/ball_position'
PREDICTED_LANDING_TOPIC = '/goalkeeper_rl/predicted_landing'
SLIDE_TARGET_TOPIC = '/goalkeeper_rl/slide_target'
TILT_TARGET_TOPIC = '/goalkeeper_rl/tilt_target'
TRAJECTORY_TOPIC = '/model/goalkeeper_robot/joint_trajectory'
BALL_POSE_TOPIC = '/model/soccer_ball/pose'
