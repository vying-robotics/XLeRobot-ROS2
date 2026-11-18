from setuptools import find_packages, setup

package_name = 'xlerobot_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vincent Ying',
    maintainer_email='vincent@vincenty.ing',
    description='Leader-arm teleoperation for the XLeRobot',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'joy_teleop = xlerobot_teleop.joy_teleop_node:main',
            'leader_follower = xlerobot_teleop.leader_follower_node:main',
            'trajectory_macro = xlerobot_teleop.trajectory_macro_node:main',
            'leader_arms_publisher = xlerobot_teleop.leader_arms_publisher_node:main',
        ],
    },
)
