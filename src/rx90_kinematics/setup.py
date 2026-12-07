from setuptools import find_packages, setup

package_name = 'rx90_kinematics'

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
    maintainer='Nadhem',
    maintainer_email='nadhemselmi5@gmail.com',
    description='Cinematique du robot Staubli RX90 : MGD et MGI analytique',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hello_rx90 = rx90_kinematics.hello_rx90:main',
            'demo_motion = rx90_kinematics.demo_motion:main',
            'fk_node = rx90_kinematics.fk_node:main',
            'ik_node = rx90_kinematics.ik_node:main',
        ],
    },
)