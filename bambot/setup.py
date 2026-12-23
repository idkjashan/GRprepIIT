from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'bambot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'map'), glob('map/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jashan',
    maintainer_email='jashanpreetsinghbrar01@gmail.com',
    description='Holonomic drive controller, wheel odometry, EKF, and Nav2 config for BAMBot.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'holonomic_drive = bambot.holonomic_drive_controller:main',
            'kiwi_odometry = bambot.odometry:main',
        ],
    },
)
