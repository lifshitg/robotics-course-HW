from setuptools import find_packages, setup

package_name = 'hw02_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Moriel Turgeman, Yuval Hadar',
    maintainer_email='todo@todo.todo',
    description='HW2 planner: configuration space, PRM and A* with waypoint execution',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'planner_node = hw02_planner.planner_node:main',
        ],
    },
)
