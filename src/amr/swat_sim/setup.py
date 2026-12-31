from glob import glob

from setuptools import find_packages, setup

name = 'swat_sim'
setup(
    name=name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Vanguard', maintainer_email='todo@todo.todo',
    description='시험용 가상 로봇 두 대와 더미 탐지', license='Apache-2.0',
    entry_points={'console_scripts': [
        'two_robots = swat_sim.two_robots:main',
        'make_map = swat_sim.make_map:main',
        'operator = swat_sim.operator:main',
    ]},
)
