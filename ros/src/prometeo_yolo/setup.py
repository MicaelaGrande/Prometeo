

from glob import glob
from setuptools import find_packages, setup

package_name = 'prometeo_yolo'

setup(
    name=package_name,
    version='0.1.0',

    packages=find_packages(exclude=['test']),

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            'share/' + package_name + '/launch',
            glob('launch/*.launch.py')
        ),
        (
            'share/' + package_name + '/models',
            glob('models/*.pt')
        ),
        (
            'share/' + package_name + '/config',
            glob('config/*.yaml')
        ),
        (
            'share/' + package_name,
            glob('README.md') + glob('requirements.txt')
        ),
    ],

    install_requires=['setuptools'],

    zip_safe=False,

    maintainer='lu',
    maintainer_email='luciacarolinalaszlo@gmail.com',

    description=(
        'PROMETEO hybrid vision: YOLO Pose detection '
        'and OpenCV geometric estimation'
    ),

    license='TODO: Confirm project license',

    extras_require={
        'test': ['pytest'],
    },

    entry_points={
        'console_scripts': [
            'yolo_node = prometeo_yolo.yolo_node:main',
            'hybrid_node = prometeo_yolo.hybrid_node:main',
        ],
    },
)
