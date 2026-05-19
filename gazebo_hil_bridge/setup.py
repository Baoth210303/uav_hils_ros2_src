from setuptools import find_packages, setup

package_name = 'gazebo_hil_bridge'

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
    maintainer='bao',
    maintainer_email='bao@todo.todo',
    description='HIL bridge between Gazebo Harmonic and Pixhawk',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hil_sensor_bridge = gazebo_hil_bridge.hil_sensor_bridge_node:main',
            'px4_actuator_bridge = gazebo_hil_bridge.px4_actuator_bridge_node:main',
            'gazebo_motor_bridge = gazebo_hil_bridge.gazebo_motor_bridge_node:main',
        ],
    },
)