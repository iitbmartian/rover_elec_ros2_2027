from setuptools import find_packages, setup

package_name = 'can_controller'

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
    maintainer='ritvik',
    maintainer_email='ritviknainawatee3@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'can_controller = can_controller.can_controller:main',
            'mobility_can = can_controller.mobility_can:main',
            'odrive_can = can_controller.odrive_can:main',
            'wrist_can = can_controller.wrist_can:main',
            'base_can = can_controller.base_can:main',
            'can_controller_1 = can_controller.can_controller_1:main'
        ],
    },
)
