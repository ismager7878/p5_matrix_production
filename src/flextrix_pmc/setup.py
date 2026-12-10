from setuptools import find_packages, setup
import os
from glob import glob


package_name = 'flextrix_pmc'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        (os.path.join('share', package_name, 'flextrix_pmc'), glob('flextrix_pmc/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rosdev',
    maintainer_email='ao.barbre@gmail.com',
    description='PMC planner and persistent production KPI tracker.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
                'pmc_node = flextrix_pmc.pmc_node:main',
                'planner = flextrix_pmc.planner:main',
                'station_tester = flextrix_pmc.station_tester:main',
        ],
    },
)
