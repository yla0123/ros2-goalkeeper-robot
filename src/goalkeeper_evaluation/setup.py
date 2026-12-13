from setuptools import find_packages, setup

package_name = 'goalkeeper_evaluation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/evaluation.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yla0123',
    maintainer_email='yla12302@gmail.com',
    description='Seeded Gazebo benchmarks for the autonomous goalkeeper',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'evaluation = goalkeeper_evaluation.evaluation:main',
            'oracle = goalkeeper_evaluation.oracle:main',
            'evaluation_shooter = goalkeeper_evaluation.shooter:main',
        ],
    },
)
