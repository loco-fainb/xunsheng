from pathlib import Path

from setuptools import find_packages, setup

package_name = 'xunsheng_mapping'
package_root = Path(__file__).resolve().parent

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [str(path.relative_to(package_root)) for path in
                                               package_root.glob('launch/*.launch.py')]),
        ('share/' + package_name + '/config', [str(path.relative_to(package_root)) for path in
                                               package_root.glob('config/*.yaml')]),
        ('share/' + package_name + '/docs', [str(path.relative_to(package_root)) for path in
                                             package_root.glob('docs/*.md')]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rufus-dargon',
    maintainer_email='3410266386@qq.com',
    description='Map-hidden online acoustic-range mapping and evaluation.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'frontier_explorer = xunsheng_mapping.frontier_explorer:main',
            'active_seeker = xunsheng_mapping.active_seeker:main',
            'compare_maps = xunsheng_mapping.compare_maps:main',
        ],
    },
)
