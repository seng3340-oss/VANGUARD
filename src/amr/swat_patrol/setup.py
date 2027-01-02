from glob import glob

from setuptools import find_packages, setup

# 패키지를 빌드(colcon build)할 때 무엇을 어디에 설치할지 정하는 파일
name = 'swat_patrol'
setup(
    name=name, version='0.1.0', packages=find_packages(exclude=['test']),
    # 코드가 아닌 파일. 여기 적힌 폴더만 설치되고, 새 파일을 추가하면 다시 빌드해야 한다
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', glob('config/*')),
        ('share/' + name + '/launch', glob('launch/*.py')),
        ('share/' + name + '/maps', glob('maps/*')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Vanguard', maintainer_email='todo@todo.todo',
    description='S.W.A.T 평시 순찰: 언도킹, 지점 순찰, 도킹', license='Apache-2.0',
    # 'ros2 run swat_patrol patrol_node' 을 하면 swat_patrol/patrol_node.py 의 main() 을 실행한다
    entry_points={'console_scripts': [
        'patrol_node = swat_patrol.patrol_node:main',
        'dock_node = swat_patrol.dock_node:main',
        'reverse_node = swat_patrol.reverse_node:main',
    ]},
)
