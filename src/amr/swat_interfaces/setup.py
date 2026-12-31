from setuptools import setup

setup(
    name='swat_interfaces', version='0.2.0', packages=['swat_interfaces'],
    data_files=[('share/ament_index/resource_index/packages', ['resource/swat_interfaces']),
                ('share/swat_interfaces', ['package.xml', 'README.md'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Vanguard', maintainer_email='todo@todo.todo', license='Apache-2.0',
    description='S.W.A.T 두 대 전술 수색의 통신 규격 (JSON)',
    entry_points={'console_scripts': ['command = swat_interfaces.command:main']})
