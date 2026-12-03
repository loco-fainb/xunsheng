from glob import glob

from setuptools import find_packages, setup

package_name = 'xunsheng_observability'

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
    description='Development-only task observability map generation and queries.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'generate_map = xunsheng_observability.generator:main',
            'query_server = xunsheng_observability.query_server:main',
        ],
    },
)
