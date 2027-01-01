from glob import glob

from setuptools import find_packages, setup

name = 'swat_tactics'
setup(
    name=name, version='0.1.0', packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', glob('launch/*.py')),
        ('share/' + name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Vanguard', maintainer_email='todo@todo.todo',
    description='S.W.A.T 두 대 전술 수색: 순찰, 큰 방 교차 진입, 작은 방 진입과 엄호, 합류', license='Apache-2.0',
    entry_points={'console_scripts': [
        'mission_manager = swat_tactics.nodes.mission_manager_node:main',
        'tactical_search = swat_tactics.nodes.tactical_search_node:main',
        'scan_filter = swat_tactics.nodes.scan_filter_node:main',
        'map_compare = swat_tactics.nodes.map_compare_node:main',
        'nav_starter = swat_tactics.nodes.nav_starter_node:main',
        'show_site = swat_tactics.nodes.show_site_node:main',
        'map_merger = swat_tactics.nodes.map_merger_node:main',
        'amr_detector = swat_tactics.nodes.amr_detector_node:main',
    ]},
)
