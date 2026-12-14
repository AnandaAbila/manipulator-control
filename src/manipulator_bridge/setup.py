from setuptools import find_packages, setup

package_name = 'manipulator_bridge'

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
    maintainer='ananda',
    maintainer_email='mail.anandaabila@gmail.com',
    description='USB serial bridge between ROS 2 joint step commands and STM32F103C8T6',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'serial_bridge_node = manipulator_bridge.serial_bridge_node:main',
        ],
    },
)
