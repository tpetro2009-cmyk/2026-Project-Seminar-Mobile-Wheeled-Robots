
from setuptools import setup
import os

package_name = 'webots_nav2_navigation'

data_files = [
    (
        'share/ament_index/resource_index/packages',
        ['resource/' + package_name],
    ),
    ('share/' + package_name, ['package.xml']),
]

folders = [
    'launch',
    'config',
    'maps',
    'protos',
    'worlds',
    'urdf',
    'behavior_trees',
    'rviz',
    'controllers',
    'scripts',
]

for folder in folders:
    if not os.path.isdir(folder):
        continue

    for current_dir, _, filenames in os.walk(folder):
        files = [
            os.path.join(current_dir, filename)
            for filename in filenames
        ]

        if files:
            install_dir = os.path.join(
                'share', package_name, current_dir
            )
            data_files.append((install_dir, files))

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=data_files,
    install_requires=['setuptools'],
    zip_safe=False,
    maintainer='Student',
    maintainer_email='student@example.com',
    description='Webots TurtleBot3 navigation with Nav2',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'run_experiments = webots_nav2_navigation.run_experiments:main',
            'plot_results = webots_nav2_navigation.plot_results:main',
        ],
    },
)
