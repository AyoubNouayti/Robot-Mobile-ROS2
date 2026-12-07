from setuptools import find_packages, setup

package_name = 'py_ihm'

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
    maintainer='Ayoub Nouayti',
    maintainer_email='ayoubnouayti63@gmail.com',
    description='PyQt5 control interface (IHM) for the ROS2 mobile robot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'ihm_ros2 = py_ihm.py_ihm:main',
        ],
    },
)
