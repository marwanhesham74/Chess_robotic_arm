from glob import glob

from setuptools import find_packages, setup

PACKAGE = 'planar_scara_test'

setup(
    name=PACKAGE,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE]),
        ('share/' + PACKAGE, ['package.xml']),
        ('share/' + PACKAGE + '/launch', glob('launch/*.launch.py')),
        ('share/' + PACKAGE + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'planar_cli = planar_scara_test.cli:main',
        'planar_demo = planar_scara_test.demo:main',
        'planar_gui = planar_scara_test.interactive_gui:main',
        'frame_diagnostics = planar_scara_test.frame_diagnostics:main',
    ]},
)
