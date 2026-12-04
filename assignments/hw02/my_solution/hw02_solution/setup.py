from setuptools import setup

setup(
    name='hw02_solution', version='0.1.0', packages=['hw02_solution'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/hw02_solution']),
        ('share/hw02_solution', ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    description='HW2 configuration space, PRM and A*', license='Apache-2.0',
    entry_points={'console_scripts': [
        'planner = hw02_solution.planner_node:main',
    ]},
)
