from glob import glob

from setuptools import find_packages, setup

package_name = 'final_project'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch',
            glob('launch/*.launch.py')),
        ('share/' + package_name + '/config',
            glob('config/*.yaml')),
        ('share/' + package_name + '/urdf',
            glob('urdf/*.urdf')),
        # worlds/ 폴더는 보관용이므로 설치하지 않는다
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='edu46',
    maintainer_email='ekqlsdlrns@naver.com',
    description='PCB robot autonomous navigation (ESP32 micro-ROS + Nav2)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'odom_dynamic_tf = final_project.odom_dynamic_tf:main',
        ],
    },
)
