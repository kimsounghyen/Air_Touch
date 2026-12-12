from glob import glob

from setuptools import setup

package_name = 'av_base'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kimsounghyen',
    maintainer_email='150234693+kimsounghyen@users.noreply.github.com',
    description='OpenRB-150 differential drive bridge for ROS 2',
    license='MIT',
    tests_require=['pytest'],
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'openrb_bridge = av_base.openrb_bridge_node:main',
            'fake_openrb = av_base.fake_openrb:main',
        ],
    },
)
