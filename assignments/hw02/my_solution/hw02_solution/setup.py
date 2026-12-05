from setuptools import setup

package_name = 'hw02_solution'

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
    maintainer='Roi Prives',
    maintainer_email='roi@example.com',
    description='HW2 C-space + PRM + A* planner',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'planner = hw02_solution.planner_node:main',
    ]},
)
