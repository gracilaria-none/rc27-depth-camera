from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'rgbd_cube_and_tower'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.json')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gracilaria',
    maintainer_email='gracilaria@example.com',
    description='三类规定单立方体 + 叠放/完整塔识别（独立包）',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cube_and_tower = rgbd_cube_and_tower.cube_node:main',
            'dashboard = rgbd_cube_and_tower.dashboard_node:main',
        ],
    },
)
