from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'sentinel_autonomy'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Soulaima Yahyaoui',
    maintainer_email='ton.email@exemple.com',
    description='Autonomy layer of the Sentinel AMR: exploration, patrol, safety, KPIs.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'patrol_manager = sentinel_autonomy.patrol_manager:main',
            'safety_governor = sentinel_autonomy.safety_governor:main',
            'frontier_explorer = sentinel_autonomy.frontier_explorer:main',
            'mission_recorder = sentinel_autonomy.mission_recorder:main',
        ],
    },
)
