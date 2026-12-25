from setuptools import setup
import os
from glob import glob

package_name = 'dual_scan_fusion'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ztl',
    maintainer_email='ztl@example.com',
    description='融合前后两个激光雷达为360度scan',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'scan_fusion_node = dual_scan_fusion.scan_fusion_node:main',
        ],
    },
)
