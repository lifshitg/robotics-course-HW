from setuptools import find_packages, setup

package_name = 'hw02_planner'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/planner.launch.py']),
        ('share/' + package_name + '/config', ['config/planner_params.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Noa Shavit',
    maintainer_email='96386484+shavitnoa@users.noreply.github.com',
    description='HW2: configuration space, PRM and A* path planning for a circular robot.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'planner = hw02_planner.planner_node:main',
            'make_figures = hw02_planner.figures:main',
        ],
    },
)
