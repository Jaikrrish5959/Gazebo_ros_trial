import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'startover_empty'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'description'), glob('description/*.xacro')),
        (os.path.join('share', package_name, 'description'), glob('description/*.urdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.rviz')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'models', 'turtlebot3_burger'), glob('models/turtlebot3_burger/*')),
        (os.path.join('share', package_name, 'models', 'blocker'), glob('models/blocker/*')),
        (os.path.join('share', package_name, 'models', 'worker'), glob('models/worker/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'ontology'), glob('ontology/*.owl')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='krish',
    maintainer_email='krishanth.k2006@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ontology_node = startover_empty.ontology_node:main',
            'situation_node = startover_empty.situation_node:main',
            'cmd_vel_filter_node = startover_empty.cmd_vel_filter_node:main',
        ],
    },
)
