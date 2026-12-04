from glob import glob

from setuptools import find_packages, setup

package_name = 'xlerobot_policy'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vincent Ying',
    maintainer_email='vincent@vincenty.ing',
    description='Skill runner: learned skills as a ROS 2 action, policy I/O through the ROS driver',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'policy_node = xlerobot_policy.policy_node:main',
            'skill_runner = xlerobot_policy.skill_runner:main',
            'skill_trials = xlerobot_policy.skill_trials:main',
        ],
    },
)
