from setuptools import find_packages, setup

package_name = 'my_robot_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='eli',
    maintainer_email='Jacqueline.torres5911@alumnos.udg.mx',
    description='Nodo de vision artificial movil (OpenCV + IA MLP + TF2)',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vision_node = my_robot_vision.vision_node:main',
        ],
    },
)
