from setuptools import find_packages, setup

package_name = 'mag_analysis_py'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools', 'matplotlib'],
    zip_safe=True,
    maintainer='nico',
    maintainer_email='1221081@isep.ipp.pt',
    description='Python ROS 2 node for analysing MAG658 magnetic field data.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mag_analysis_node = mag_analysis_py.mag_analysis:main',
            'mag_analysis_node2 = mag_analysis_py.mag_analysis2:main',
            'mag_analysis_node3 = mag_analysis_py.mag_analysis3:main',
            'mag_live_plot = mag_analysis_py.mag_live_plot:main',
        ],
    },
)
