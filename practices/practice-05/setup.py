from glob import glob

from setuptools import setup

package = 'practice5_slam'

setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        *[('share/' + package + '/' + directory, glob(directory + '/*' + extension))
          for directory, extension in [('launch', '.launch.py'), ('worlds', '.wbt'),
                                       ('protos', '.proto'), ('maps', '.pgm'), ('maps', '.yaml'),
                                       ('config', '.yaml'), ('urdf', '.urdf'), ('rviz', '.rviz')]],
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MXLev',
    maintainer_email='MXLev@users.noreply.github.com',
    description='Compare LiDAR SLAM and encoder odometry in Webots, variant 13.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['experiment = practice5_slam.experiment:main',
                                     'scan_order = practice5_slam.scan_order:main']},
)
