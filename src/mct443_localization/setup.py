from glob import glob

from setuptools import setup

package_name = 'mct443_localization'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443 team',
    maintainer_email='team@mct443.local',
    description='Wheel odometry + IMU EKF localization.',
    license='MIT',
    entry_points={'console_scripts': [
        'wheel_odometry = mct443_localization.wheel_odometry:main',
        'localization_evaluator = mct443_localization.localization_evaluator:main',
    ]},
)
