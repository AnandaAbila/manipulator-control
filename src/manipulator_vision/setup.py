import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'manipulator_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ananda',
    maintainer_email='mail.anandaabila@gmail.com',
    description='USB camera vision pipeline and 2D-to-3D target estimator for 4-DOF manipulator',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'vision_node = manipulator_vision.vision_node:main',
        ],
    },
)
