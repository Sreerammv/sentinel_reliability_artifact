from setuptools import setup
import os
from glob import glob

package_name = 'sentinel_reliability'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sreeram M.V.',
    maintainer_email='mvsreeramblr@gmail.com',
    description='SENTINEL core reliability extraction pipeline for range-only LiDAR robots',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'reliability_monitor = sentinel_reliability.reliability_monitor:main',
            'cross_modal_consistency = sentinel_reliability.cross_modal_consistency:main',
            'reliability_adapter = sentinel_reliability.reliability_adapter:main',
        ],
    },
)
