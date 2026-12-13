from setuptools import find_packages, setup
from glob import glob

package_name = 'final_project'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        # worlds/는 본인 보관용이라 설치하지 않는다 (강사님 제출 규칙)
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sahun',
    maintainer_email='hoonie8530@gachon.ac.kr',
    description='Final project: PCB robot navigation with Nav2 and micro-ROS',
    license='Apache-2.0',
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
