from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'bones_sim'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'assets', 'ui'), glob('assets/ui/*')),
        (os.path.join('share', package_name, 'assets', 'worlds'), glob('assets/worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Bones Systems',
    maintainer_email='dev@bones-systems.local',
    description='Bones autonomous UAV control, mission, VFX, and GCS stack',
    license='Proprietary',
    entry_points={
        'console_scripts': [
            'flight_controller = bones_sim.flight_controller:main',
            'mission_manager = bones_sim.mission_manager:main',
            'desktop_gui = bones_sim.desktop_gui:main',
            'tf_broadcaster = bones_sim.tf_broadcaster:main',
        ],
    },
)
