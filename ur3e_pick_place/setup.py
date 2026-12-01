from glob import glob

from setuptools import find_packages, setup

package_name = 'ur3e_pick_place'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Yonnas Alemu',
    maintainer_email='yalemu@users.noreply.github.com',
    description='Grasp planning and robot control for UR3e pick and place (ENPM662 Project 2, Part C)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pick_place = ur3e_pick_place.pick_place_node:main',
            'mock_controller = ur3e_pick_place.mock_controller:main',
            'plot_plan = ur3e_pick_place.plot_plan:main',
        ],
    },
)
