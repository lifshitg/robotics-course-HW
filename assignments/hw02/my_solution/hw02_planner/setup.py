from setuptools import setup

setup(
    name='hw02_planner',
    version='0.1.0',
    packages=['hw02_planner'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/hw02_planner']),
        ('share/hw02_planner', ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy', 'scipy', 'matplotlib'],
    tests_require=['pytest'],
    zip_safe=True,
    maintainer='HW02 student',
    maintainer_email='student@example.invalid',
    description='Configuration space, PRM and A* navigation for HW02',
    license='Apache-2.0',
    entry_points={'console_scripts': ['plan = hw02_planner.node:main']},
)
