from setuptools import setup

package_name = 'hw02_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Eli',
    maintainer_email='student@example.com',
    description='HW2: configuration space, PRM and A* planner with go_to waypoint execution.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'planner = hw02_planner.planner_node:main',
        ],
    },
)
