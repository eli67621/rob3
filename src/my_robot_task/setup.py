from setuptools import find_packages, setup

package_name = 'my_robot_task'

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
    description='FSM y planificacion evasora de obstaculos para robot movil',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'task_fsm_node = my_robot_task.task_fsm_node:main',
        ],
    },
)
