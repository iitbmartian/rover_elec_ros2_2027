import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'wheel_node_test_kf_f411'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aaravb',
    maintainer_email='emphiasarmlorn@gmail.com',
    description='Single-wheel KF test rig on F411 (no IK, no PID), with gyro+accel fusion, '
                 'runtime IMU-axis select and runtime wheel-id select - see package.xml/README.md',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'wheel_teleop_node = wheel_node_test_kf_f411.wheel_teleop_node:main',
            'fused_data_can_bridge = wheel_node_test_kf_f411.fused_data_can_bridge:main',
            'live_wheel_plot = wheel_node_test_kf_f411.live_wheel_plot:main',
            'debug_cli = wheel_node_test_kf_f411.debug_cli:main',
            'keyboard_joy = wheel_node_test_kf_f411.keyboard_joy:main',
            'zero_calibrate = wheel_node_test_kf_f411.zero_calibrate:main',
            'autocalibrate = wheel_node_test_kf_f411.autocalibrate:main',
        ],
    },
)
