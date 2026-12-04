from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

import os

# Workspace locations (2026-12-03). The sim setup (frontier-explorer gazebo-sim/setup/2_user_setup.sh)
# puts every workspace under WS_ROOT, the directory that contains the frontier-explorer repo.
# The patched copy is installed as <WS_ROOT>/PX4-Autopilot/launch/px4_sitl_ros2.launch.py, so:
#   PX4_DIR  = PX4_DIR env, else $WS_ROOT/PX4-Autopilot (WS_ROOT env), else the PX4 tree this file is in, else ~/PX4-Autopilot
#   WS_ROOT  = WS_ROOT env, else the parent of PX4_DIR, else ~
# Gazebo models/worlds: $WS_ROOT/.simulation-gazebo ; sim scripts: $WS_ROOT/ros_proj/gazebo_start
def _resolve_paths():
    here = os.path.dirname(os.path.realpath(__file__))
    px4 = os.environ.get('PX4_DIR')
    if not px4 and os.environ.get('WS_ROOT'):
        px4 = os.path.join(os.path.expanduser(os.environ['WS_ROOT']), 'PX4-Autopilot')
    if not px4 and os.path.basename(here) == 'launch' and os.path.basename(os.path.dirname(here)) == 'PX4-Autopilot':
        px4 = os.path.dirname(here)
    if not px4:
        px4 = os.path.expanduser('~/PX4-Autopilot')
    px4 = os.path.abspath(os.path.expanduser(px4))
    ws = os.environ.get('WS_ROOT')
    if ws:
        ws = os.path.abspath(os.path.expanduser(ws))
    elif os.path.basename(px4) == 'PX4-Autopilot':
        ws = os.path.dirname(px4)
    else:
        ws = os.path.expanduser('~')
    return px4, ws

PX4_DIR, WS_ROOT = _resolve_paths()
SIM_STORE = os.path.join(WS_ROOT, '.simulation-gazebo')
GAZEBO_START = os.path.join(WS_ROOT, 'ros_proj', 'gazebo_start')


def generate_launch_description():

    # mavros start up
    mavros_start_cmd = ExecuteProcess(
        cmd = ["ros2 launch",
        "mavros",
        "px4.launch",
        "fcu_url:=udp://:14540@127.0.0.1:14555"],
        output = "both",
        shell = True
    )

    # Micro XRCE Agent（PX4 <-> ROS2）
    micro_xrce_start_cmd = ExecuteProcess(
        cmd=['MicroXRCEAgent', 'udp4', '-p', '8888'],
        shell=False,
        output='screen'
    )

    # PX4 path: module-level PX4_DIR (see _resolve_paths)
    PX4_BIN = os.path.join(PX4_DIR, 'build/px4_sitl_default/bin/px4')

    # 1st PX4 instance
    px4_instance0 = ExecuteProcess(
        cmd=[
            PX4_BIN,
            '-i', '0'
        ],
        additional_env={
            'PX4_GZ_STANDALONE': '1',
            'PX4_SYS_AUTOSTART': '4001',
            'PX4_GZ_MODEL_POSE': '-6,0',
            'PX4_SIM_MODEL': 'gz_x500_depth'
        },
        output='screen'
    )

    # 2nd PX4 instance
    px4_instance1 = ExecuteProcess(
        cmd=[PX4_BIN, '-i', '1'],
        additional_env={
            'PX4_GZ_STANDALONE': '1',
            'PX4_SYS_AUTOSTART': '4001',
            'PX4_GZ_MODEL_POSE': '0,2',
            'PX4_SIM_MODEL': 'gz_x500'
        },
        output='screen'
    )

    # launch gazebo
    gazebo_start_cmd = ExecuteProcess(
            cmd=[
                'gz', 'sim',
                # LaunchConfiguration('world'),
                # '--verbose'
            ],
            shell=False,
            output='screen'
    )

    # gazebo simulation startup script
    gazebo_simulation_cmd = ExecuteProcess(
        cmd=[
            'python3',
            GAZEBO_START+'/simulation-gazebo',
            '--model_store', SIM_STORE,
        ],
        output='screen'
    )

    # launch ros_gz_bridge parameter_bridge
    depth_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='depth_camera_bridge',
        arguments=[
            '/depth_camera@sensor_msgs/msg/Image@gz.msgs.Image',
        ],
        output='screen'
    )

    lidar_point_bridge_node = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='lidar_points_bridge',
        arguments=[
            '/world/default/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan/points@sensor_msgs/msg/PointCloud2@gz.msgs.PointCloudPacked',
        ],
        remappings=[
            ('/world/default/model/x500_lidar_2d_0/link/link/sensor/lidar_2d_v2/scan/points',
            '/lidar_points')
        ],
        output='screen'
    )

    # best effort depth image publish script
    best_effort_depth_img_pub = ExecuteProcess(
        cmd=[
            'python3',
            GAZEBO_START+'/depth_gz_bridge.py',
        ],
        output='screen'
    )

    # best effort lidar points publish script
    best_effort_lidar_points_pub = ExecuteProcess(
        cmd=[
            'python3',
            GAZEBO_START+'/lidar_gz_bridge.py',
        ],
        output='screen'
    )

    return LaunchDescription([
        mavros_start_cmd,
        gazebo_simulation_cmd,
        px4_instance0,
        # px4_instance1,
        micro_xrce_start_cmd,
        # lidar_point_bridge_node,
        depth_bridge_node,
        best_effort_depth_img_pub,
        # best_effort_lidar_points_pub,
    ])
