from setuptools import find_packages, setup

package_name = 'uav_frontier_exploration'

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
    maintainer='sevren',
    maintainer_email='sevren@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        	'exploration_manager = uav_frontier_exploration.exploration_manager:main',
            'vision_relay = uav_frontier_exploration.vision_relay:main',
            'extrinsic_node = uav_frontier_exploration.extrinsic_node:main',
            'sim_exploration_manager = uav_frontier_exploration.sim.exploration_manager:main',
        ],
    },
)
