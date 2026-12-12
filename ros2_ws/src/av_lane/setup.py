from glob import glob
from setuptools import setup

package_name = 'av_lane'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kimsounghyen',
    maintainer_email='kimsounghyen@users.noreply.github.com',
    description='웹캠 차선 인식 + 차선 추종',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lane_detector = av_lane.lane_detector:main',
            'lane_follower = av_lane.lane_follower:main',
        ],
    },
)
