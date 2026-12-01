import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'echomaze_sim'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'models', 'echomaze_robot'), glob('models/echomaze_robot/*')),
        (os.path.join('share', package_name, 'scripts'), glob('scripts/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ali Omar',
    maintainer_email='191811402+AliOmarAbdelhady@users.noreply.github.com',
    description='Gazebo Harmonic simulation package, TT motor physics model, and firmware HAL bridge for EchoMaze',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sim_adapter = echomaze_sim.sim_adapter:main',
        ],
    },
)
