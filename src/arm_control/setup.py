import glob

from setuptools import find_packages, setup

package_name = 'arm_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob.glob('launch/*.launch.py')),
        ('share/' + package_name + '/web', glob.glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ritvik',
    maintainer_email='ritviknainawatee3@gmail.com',
    description='Shoulder/elbow ODrive control: brakes, browser GUI, command-line tool',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'arm_brakes = arm_control.arm_brakes:main',
            'arm_gui = arm_control.arm_gui:main',
            'arm_cmd = arm_control.arm_cmd:main',
        ],
    },
)
