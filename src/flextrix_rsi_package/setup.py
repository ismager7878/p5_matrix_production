from glob import glob

from setuptools import find_packages, setup

package_name = 'flextrix_rsi_package'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Petur Hammer',
    maintainer_email='phamme24@student.aau.dk',
    description='TODO: Package description',
    license='MIT-0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'rsi_interface = flextrix_rsi_package.rsi_interface:main'
        ],
    },
)
