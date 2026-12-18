from glob import glob
import os

from setuptools import find_packages
from setuptools import setup

package_name = 'fossbot_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        # The MediaPipe model, if downloaded into models/ (see README.md)
        (os.path.join('share', package_name, 'models'),
            glob('models/*.task')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='zuziaa1520',
    maintainer_email='your-email@example.com',
    description='Click-to-drive and hand gesture control for the FOSSBot.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'click_drive_node = fossbot_control.click_drive_node:main',
            'gesture_node = fossbot_control.gesture_node:main',
            'dashboard_node = fossbot_control.dashboard_node:main',
        ],
    },
)
