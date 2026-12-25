from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'solo_amr_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'weights'), glob('weights/*.pt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jtw',
    maintainer_email='jtw@example.com',
    description='Fixed webcam + AMR OAK-D vision nodes for solo TurtleBot4 mission.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'webcam_vision_node = solo_amr_vision.webcam_vision_node:main',
            'amr_vision_node = solo_amr_vision.amr_vision_node:main',
        ],
    },
)
