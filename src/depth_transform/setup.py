from setuptools import find_packages, setup

package_name = 'depth_transform'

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
            'depth_checker = depth_transform.depth_checker:main',
            'depth_to_3d_ts = depth_transform.depth_to_3d_ts:main',
            'depth_to_3d = depth_transform.depth_to_3d:main',
            'depth_to_nav_goal = depth_transform.depth_to_nav_goal:main',
            'depth_to_nav_goal_ts = depth_transform.depth_to_nav_goal_ts:main',

        ],
    },
)
