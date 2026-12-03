from glob import glob

from setuptools import find_packages, setup

package_name = 'xunsheng_acoustics'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rufus-dargon',
    maintainer_email='3410266386@qq.com',
    description='Reproducible task-level acoustic observation simulation.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'observation_node = xunsheng_acoustics.observation_node:main',
            'stage2_check = xunsheng_acoustics.stage2_check:main',
        ],
    },
)
