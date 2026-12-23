from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'bambot_cv'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jashan',
    maintainer_email='jashanpreetsinghbrar01@gmail.com',
    description='Vision package for detecting colored cubes.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cube_detector = bambot_cv.cube_detector:main',
            'cameramove = bambot_cv.cameramove:main',
            'armcontroller = bambot_cv.armcontroller:main',
        ],
    },
)
