import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'resto_bot'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Pasang file config (mis. tables_dummy.yaml) ke share/ supaya
        # bisa ditemukan lewat get_package_share_directory saat runtime.
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # Launch file (kalau nanti ditambahkan).
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tim resto_bot',
    maintainer_email='workgusde@gmail.com',
    description='Robot pelayan restoran - order manager, antrean, state machine, Nav2.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Entry point untuk ticket #3
            'order_manager = resto_bot.order_manager:main',
        ],
    },
)
