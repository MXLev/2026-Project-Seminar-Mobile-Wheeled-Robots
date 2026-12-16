from glob import glob

from setuptools import setup

package = 'practice6_nav2'
resources = ['behavior_trees', 'config', 'maps', 'protos', 'rviz', 'urdf', 'worlds']

setup(
    name=package,
    version='0.1.0',
    packages=[package],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package]),
        ('share/' + package, ['package.xml']),
        (f'share/{package}/launch', glob('launch/*.launch.py')),
        *((f'share/{package}/{folder}', glob(f'{folder}/*.*')) for folder in resources),
    ],
    install_requires=['setuptools'],
    maintainer='MXLev',
    maintainer_email='MXLev@users.noreply.github.com',
    description='Navigation around the digits 1 and 3 in Webots',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'experiment = practice6_nav2.experiment:main',
        'run_series = practice6_nav2.series:main',
        'plot_runs = practice6_nav2.results:main',
    ]},
)
