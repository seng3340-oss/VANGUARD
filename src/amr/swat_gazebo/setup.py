from glob import glob

from setuptools import find_packages, setup

name = 'swat_gazebo'
setup(
    name=name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.py')),
        ('share/' + name + '/measured', glob('measured/*')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Vanguard', maintainer_email='todo@todo.todo',
    description='가제보 시연장과 터틀봇4 두 대', license='Apache-2.0',
    entry_points={'console_scripts': ['gz_base = swat_gazebo.gz_base:main', 'gz_judge = swat_gazebo.gz_judge:main', 'gz_record = swat_gazebo.gz_record:main', 'make_world = swat_gazebo.world:main']},
)
