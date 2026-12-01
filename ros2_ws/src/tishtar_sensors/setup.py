from setuptools import find_packages, setup

package_name = 'tishtar_sensors'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sepid',
    maintainer_email='sepid@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'tfmini_node = tishtar_sensors.tfmini_node:main',
            'imu_node = tishtar_sensors.imu_node:main',
            'ultrasonic_node = tishtar_sensors.ultrasonic_node:main',
        ],
    },
    )
