from setuptools import find_packages, setup

package_name = 'day3'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hv-10',
    maintainer_email='hoyeon-lee025@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'nav_to_pose = day3.nav_to_pose:main',
            'nav_through_poses = day3.nav_through_poses:main',
            'follow_waypoints = day3.follow_waypoints:main',
            'create_path = day3.create_path:main',
            'mail_delivery = day3.mail_delivery:main',
            'patrol_loop = day3.patrol_loop:main',
        ],
    },
)
