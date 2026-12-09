from setuptools import find_packages, setup

package_name = 'goalkeeper_planner'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yla0123',
    maintainer_email='yla12302@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_viewer = goalkeeper_planner.camera_viewer:main',
            'ball_detector = goalkeeper_planner.ball_detector:main',
            'train_goalkeeper_ppo = goalkeeper_planner.train_goalkeeper_ppo:main',
            'rl_policy_node = goalkeeper_planner.rl_policy_node:main',
            'camera = goalkeeper_planner.camera:main',
            'interceptor = goalkeeper_planner.interceptor:main',
        ],
    },
)