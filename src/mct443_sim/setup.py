from glob import glob

from setuptools import setup

package_name = 'mct443_sim'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/scripts', glob('scripts/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443 team',
    maintainer_email='team@mct443.local',
    description='Gazebo Harmonic simulation of the MCT443 track and robot.',
    license='MIT',
    entry_points={'console_scripts': [
        'sim_sensor_adapter = mct443_sim.sim_sensor_adapter:main',
    ]},
)
