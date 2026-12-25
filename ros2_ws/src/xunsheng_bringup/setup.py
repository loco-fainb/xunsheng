from glob import glob

from setuptools import find_packages, setup

package_name = 'xunsheng_bringup'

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
        ('share/' + package_name + '/config', glob('config/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rufus-dargon',
    maintainer_email='3410266386@qq.com',
    description='Launch and configuration package for the Xunsheng system.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'drive_guard = xunsheng_bringup.drive_guard:main',
            'set_initial_pose = xunsheng_bringup.set_initial_pose:main',
        ],
    },
)
