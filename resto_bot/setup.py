import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'resto_bot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'models', 'resto_waffle'), glob('models/resto_waffle/*')),
        (os.path.join('share', package_name, 'models', 'obstacle_box'), glob('models/obstacle_box/*')),
        (os.path.join('share', package_name, 'models', 'obstacle_zigzag'), glob('models/obstacle_zigzag/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Maleka Ghaniya',
    maintainer_email='malekaghaniya0809@gmail.com',
    description='Simulasi robot pengantar makanan restoran (TurtleBot3 + Gazebo Harmonic) untuk FP Robotika',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            # Entry point untuk ticket #3
            'order_manager = resto_bot.order_manager:main',
            # Helper ambil koordinat meja dari RViz (ticket #8)
            'pick_points = resto_bot.pick_points:main',
            'send_batches = resto_bot.send_batches:main',
            'metrics_logger = resto_bot.metrics_logger:main',
        ],
    },
)
