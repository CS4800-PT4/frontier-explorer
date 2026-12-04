from setuptools import find_packages, setup

package_name = 'sim_frontier_exploration'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='CS4800 PT4',
    maintainer_email='cs4800-pt4@todo.todo',
    description='Gazebo sim frontier explorer (warehouse explorer), moved from uav_frontier_exploration/sim',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'sim_exploration_manager = sim_frontier_exploration.exploration_manager:main',
        ],
    },
)
