import os
from glob import glob
from setuptools import setup

package_name = 'arm_sim'
setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='student',
    maintainer_email='student@example.com',
    description='6-DOF arm DH/IK/pick-and-place simulation',
    license='MIT',
    entry_points={'console_scripts': [
        'pick_place = arm_sim.pick_place_node:main',
        'self_test = arm_sim.self_test:main',
        'generate_urdf = arm_sim.generate_urdf:main',
    ]},
)
