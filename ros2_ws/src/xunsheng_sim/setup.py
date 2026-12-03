from glob import glob
from pathlib import Path

from setuptools import find_packages, setup

package_name = 'xunsheng_sim'


def asset_files(directory):
    """Install an asset tree while preserving paths below the package share."""
    root = Path(directory)
    entries = []
    for path in root.rglob('*'):
        if path.is_file():
            destination = Path('share') / package_name / path.parent
            entries.append((str(destination), [str(path)]))
    return entries


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name, ['ASSET_SOURCES.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ] + asset_files('worlds') + asset_files('models'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rufus-dargon',
    maintainer_email='3410266386@qq.com',
    description='Gazebo worlds and local model assets for Xunsheng.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'source_truth_node = xunsheng_sim.source_truth_node:main',
        ],
    },
)
