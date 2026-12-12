from setuptools import setup

package_name = 'mct443_control'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443 team',
    maintainer_email='team@mct443.local',
    description='Lane-following and obstacle lane-change motion controller.',
    license='MIT',
    entry_points={'console_scripts': [
        'lane_controller = mct443_control.lane_controller:main',
    ]},
)
