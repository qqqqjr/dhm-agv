from setuptools import find_packages, setup

package_name = 'serial_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools','pyserial'],
    zip_safe=True,
    maintainer='ztl',
    maintainer_email='ztl@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        'motor_controller_node = serial_control.motor_controller_node:main',
        'odom_node = serial_control.odom_node:main',
        'face_recognition_node = serial_control.face_recognition_node:main',
        'odom_publisher = serial_control.odom_publisher:main',
        'onepoint = serial_control.onepoint:main',
        'rotate_calib = serial_control.rotate_calib:main',
        'odom_distance_test = serial_control.odom_distance_test:main',
        'odom_calib_test = serial_control.odom_calib_test:main',

        ],
    },
)
