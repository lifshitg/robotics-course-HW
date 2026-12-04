from setuptools import setup

setup(
    name='hw02_plan', version='0.1.0', packages=['hw02_plan'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/hw02_plan']),
        ('share/hw02_plan', ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Yuval Bublil', maintainer_email='yuvalbublil2@gmail.com',
    description='Configuration space, PRM and A* planner for HW2', license='Apache-2.0',
    entry_points={'console_scripts': [
        'plan = hw02_plan.plan:main',
    ]},
)
