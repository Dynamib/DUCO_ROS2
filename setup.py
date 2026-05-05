from setuptools import find_packages, setup

package_name = 'patient_calibration'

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
    maintainer='dy',
    maintainer_email='dy@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
   entry_points={
    'console_scripts': [
        'calibrate = patient_calibration.calibration_node1:main',
        'moxibustion_server = patient_calibration.moxibustion_action_server:main',
    ],
},
)
