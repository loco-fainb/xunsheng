from glob import glob

from setuptools import find_packages, setup

package_name = 'xunsheng_eval'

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
    description='Automated checks and experiment evaluation for Xunsheng.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'short_navigation_check = xunsheng_eval.short_navigation_check:main',
            'navigation_baseline = xunsheng_eval.navigation_baseline:main',
            'door_trial = xunsheng_eval.door_trial:main',
            'pilot_nav_start = xunsheng_eval.pilot_nav_start:main',
            'trial_evaluator = xunsheng_eval.trial_evaluator:main',
            'batch_runner = xunsheng_eval.batch_runner:main',
            'experiment_trial = xunsheng_eval.experiment_trial:main',
            'analyze_experiments = xunsheng_eval.analysis:main',
        ],
    },
)
