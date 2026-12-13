from setuptools import find_packages, setup

package_name = 'goalkeeper_rl'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/models', ['models/surrogate_v6.zip']),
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
            'rl_shooter = goalkeeper_rl.shooter:main',
            'rl_camera = goalkeeper_rl.camera:main',
            'rl_control = goalkeeper_rl.control:main',
            'rl_interceptor = goalkeeper_rl.interceptor:main',
        ],
    },
)
