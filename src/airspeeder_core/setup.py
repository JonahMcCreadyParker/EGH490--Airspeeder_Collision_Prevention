import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'airspeeder_core'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jonah McCready-Parker',
    maintainer_email='jjmp21204@gmail.com',
    description='Core ROS 2 package for the Airspeeder collision-risk thesis project.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
    'console_scripts': [
        'vehicle_state_publisher = airspeeder_core.vehicle_state_publisher:main',
        'vehicle_state_listener = airspeeder_core.vehicle_state_listener:main',
        'gazebo_state_adapter = airspeeder_core.gazebo_state_adapter:main',
        'trajectory_predictor = airspeeder_core.trajectory_predictor:main',
        'collision_risk_node = airspeeder_core.collision_risk_node:main',
        'acceleration_controller = airspeeder_core.acceleration_controller:main',
        'prediction_error_recorder = airspeeder_core.prediction_error_recorder:main',
    ],
},
)
