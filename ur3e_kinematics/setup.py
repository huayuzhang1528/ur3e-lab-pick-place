from setuptools import setup

package_name = 'ur3e_kinematics'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/data', ['data/ur3e_enme480_gazebo.urdf']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Huayu Zhang',
    maintainer_email='huayuzhang1528@users.noreply.github.com',
    description='UR3e kinematics, FK/IK validation and workspace study (ENPM662 Project 2, Part A)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'frames = ur3e_kinematics.frames:main',
            'validate_fk = ur3e_kinematics.validate_fk:main',
            'validate_ik = ur3e_kinematics.validate_ik:main',
            'workspace = ur3e_kinematics.workspace:main',
            'gazebo_validation = ur3e_kinematics.gazebo_validation:main',
            'velocity_ik = ur3e_kinematics.velocity_ik:main',
        ],
    },
)
