from setuptools import find_packages, setup

package_name = 'mag_localization_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nico',
    maintainer_email='1221081@isep.ipp.pt',
    description='ROS 2 node that estimates presence and bearing of a magnetic target.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mag_localization_node = mag_localization_py.mag_localization:main',
        ],
    },
)
