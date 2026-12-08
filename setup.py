import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'esp_4dof_arm'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'cad'), glob('cad/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nallimilli Sarath Pavan Kumar Reddy, Palthi Anji',
    maintainer_email='24bsm040@iiitdmj.ac.in',
    description='4-DOF (R-3R) ESP32 Robotic Arm with Forward/Inverse Kinematics, TF2, and RViz2 Animation',
    license='BSD-3-Clause',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sine_wave_joint_publisher = esp_4dof_arm.sine_wave_joint_publisher:main',
            'forward_kinematics_verifier = esp_4dof_arm.forward_kinematics_verifier:main',
            'test_fk_standalone = esp_4dof_arm.test_fk_standalone:main',
        ],
    },
)
