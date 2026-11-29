import os
from glob import glob

from setuptools import setup

package_name = 'c30d_viz'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='laijinxuan',
    maintainer_email='laijinxuan@example.com',
    description='C30D 车体线稿轮廓',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'car_outline = c30d_viz.car_outline:main',
            'scan_filter = c30d_viz.scan_filter:main',
        ],
    },
)
