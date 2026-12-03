from glob import glob

from setuptools import find_packages, setup

package_name = 'xunsheng_planner'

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
    description='Unified active acoustic search policies and action execution.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'policy_node = xunsheng_planner.policy_node:main',
            'action_executor = xunsheng_planner.action_executor:main',
            'stage5_check = xunsheng_planner.stage5_check:main',
            'interface_check = xunsheng_planner.interface_check:main',
            'navigation_check = xunsheng_planner.navigation_check:main',
        ],
    },
)
