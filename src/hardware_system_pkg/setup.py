import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'hardware_system_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tu_nombre',
    maintainer_email='tu_email@example.com',
    description='Paquete de orquestacion y comunicacion ROS 2',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'emulador_node = hardware_system_pkg.emulador_node:main',
            'monitor_node = hardware_system_pkg.monitor_node:main',
            'operador_node = hardware_system_pkg.operador_node:main',
        ],
    },
)
