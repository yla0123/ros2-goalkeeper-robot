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
            'camera = goalkeeper_planner.camera:main',
            'planner = goalkeeper_planner.planner:main',
            'data_collector = goalkeeper_planner.data_collector:main',
        ],
    },
)
