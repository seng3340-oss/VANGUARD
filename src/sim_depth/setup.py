from setuptools import find_packages, setup

package_name = 'sim_depth'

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
            'sim_depth_checker = sim_depth.sim_depth_checker:main',
            'sim_depth_to_3d = sim_depth.sim_depth_to_3d:main',
            'sim_depth_to_nav_goal = sim_depth.sim_depth_to_nav_goal:main',
            'sim_nav_to_person = sim_depth.sim_nav_to_person:main',
        ],
    },
)
