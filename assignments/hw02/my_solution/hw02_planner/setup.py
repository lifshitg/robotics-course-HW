from setuptools import setup

setup(
    name='hw02_planner', version='0.1.0', packages=['hw02_planner'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/hw02_planner']),
        ('share/hw02_planner', ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='HW2 student', maintainer_email='student@example.invalid',
    description='HW2 configuration space, PRM and A* planner', license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'solution = hw02_planner.solution:main',
    ]},
)
