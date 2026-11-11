from setuptools import find_packages, setup
import os
from glob import glob


package_name = 'flextrix_kuka_stations'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join("share", package_name, "launch"), glob("launch/*")),
        (os.path.join('share', package_name, 'flextrix_kuka_stations'), glob('flextrix_kuka_stations/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Petur Hammer',
    maintainer_email='phamme24@student.aau.dk',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'kuka_mover = flextrix_kuka_stations.kuka_mover:main'
        ],
    },
)
