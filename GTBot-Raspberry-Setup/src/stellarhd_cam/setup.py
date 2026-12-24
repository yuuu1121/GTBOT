from glob import glob

from setuptools import find_packages, setup

package_name = 'stellarhd_cam'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hero',
    maintainer_email='kwbnoa1234@gmail.com',
    description='stellarHD USB 카메라 퍼블리셔 + 노출 시각표 발행',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_node = stellarhd_cam.camera_node:main',
            'bag2mp4 = stellarhd_cam.bag2mp4:main',
        ],
    },
)
