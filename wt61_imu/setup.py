from setuptools import find_packages, setup

package_name = 'wt61_imu'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/imu.launch.py']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='ztl',
    maintainer_email='ztl@todo.todo',
    description='WT61 IMU ROS2 driver node',
    license='MIT',
    entry_points={
        'console_scripts': [
            'imu_node = wt61_imu.imu_node:main',
            'odom_ekf_node = wt61_imu.odom_ekf_node:main',
            'imu_calib = wt61_imu.imu_calib:main',
        ],
    },
)
