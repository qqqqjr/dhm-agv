from setuptools import find_packages, setup

package_name = 'my_robot_description'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', ['urdf/diff_drive_robot.urdf.xacro']),
        ('share/' + package_name + '/launch', [
            'launch/display.launch.py',
            'launch/joint_state_publisher.launch.py',
        ]),
        ('share/' + package_name + '/rviz', ['rviz/my_robot.rviz']),
    ],

    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ztl',
    maintainer_email='ztl@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
