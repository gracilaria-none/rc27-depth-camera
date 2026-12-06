from glob import glob
from setuptools import find_packages, setup

package_name = 'rgbd_shape_detector'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.json')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gracilaria',
    maintainer_email='gracilaria@example.com',
    description='RGB-D red/blue + cube/sphere detector (incl. red-blue mixed cubes)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'detector_node = rgbd_shape_detector.detector_node:main',
            'scene_simulator = rgbd_shape_detector.scene_simulator:main',
            'benchmark_synthetic = rgbd_shape_detector.benchmark_synthetic:main',
            'dashboard = rgbd_shape_detector.dashboard_node:main',
        ],
    },
)
