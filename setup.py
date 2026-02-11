from setuptools import find_packages, setup

package_name = 'acc_interface'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
	('share/acc_interface/launch', ['launch/acc_system.launch.py']),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='tanawatondum@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'tcp_telemetry_rx = acc_interface.tcp_telemetry_rx:main',
	'acc_gui = acc_interface.acc_gui:main',
        'setpoint_pub = acc_interface.setpoint_pub:main',
	'tcp_cmd_tx = acc_interface.tcp_cmd_tx:main',
	],
    },
)
