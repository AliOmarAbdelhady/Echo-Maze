from setuptools import find_packages, setup

package_name = 'echomaze_bridge'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ali Omar',
    maintainer_email='191811402+AliOmarAbdelhady@users.noreply.github.com',
    description='TCP ROS 2 bridge for EchoMaze robot speaking protocol v2',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge_node = echomaze_bridge.bridge_node:main',
        ],
    },
)
