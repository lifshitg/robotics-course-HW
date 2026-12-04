from setuptools import find_packages, setup

package_name = 'hw02_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yoav Levin',
    maintainer_email='yoavlev555@gmail.com',
    description='HW2: configuration space, Halton PRM and A* for a circular robot',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'planner_node = hw02_planner.ros.planner_node:main',
        ],
    },
)