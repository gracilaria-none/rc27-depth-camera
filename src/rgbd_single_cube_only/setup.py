from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'rgbd_single_cube_only'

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
    description='只识别红/蓝/红蓝混色三种规定边长立方体的严格版本',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cube_only = rgbd_single_cube_only.cube_node:main',
            'dashboard = rgbd_single_cube_only.dashboard_node:main',
        ],
    },
)
