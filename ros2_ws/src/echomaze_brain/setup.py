import os

from setuptools import find_packages, setup

package_name = 'echomaze_brain'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         [os.path.join('launch', f) for f in os.listdir('launch')] if os.path.isdir('launch') else []),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ali Omar',
    maintainer_email='191811402+AliOmarAbdelhady@users.noreply.github.com',
    description='Autonomous maze exploration, flood-fill navigation, and path planning core for EchoMaze',
    license='MIT',
    entry_points={
        'console_scripts': [
            'brain_node = echomaze_brain.brain_node:main',
        ],
    },
)
