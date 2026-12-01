from setuptools import find_packages, setup

package_name = 'echomaze_ui_bridge'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'websockets>=10'],
    zip_safe=True,
    maintainer='Ali Omar',
    maintainer_email='191811402+AliOmarAbdelhady@users.noreply.github.com',
    description='FastAPI HTTP and WebSocket UI Bridge serving canonical contract on :8080',
    license='MIT',
    entry_points={
        'console_scripts': [
            'ui_bridge_node = echomaze_ui_bridge.ui_bridge_node:main',
        ],
    },
)
