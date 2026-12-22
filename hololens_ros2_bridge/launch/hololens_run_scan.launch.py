"""
HoloLens long-throw depth as /scan, live or from a saved run.

Live (HoloLens app running, hl2ss from project_hl2ss/codes):
  ros2 launch hololens_ros2_bridge hololens_run_scan.launch.py live:=true slam:=true
  (optional host:=<ip>; default reads project_hl2ss/codes/ip_address.txt)

Replay a saved run:
  ros2 launch hololens_ros2_bridge hololens_run_scan.launch.py \
      run_dir:=/home/mayooran/Documents/temp/run1 rate:=1.0 rviz:=true slam:=false

Nodes:
  hololens_live_scan or hololens_run_to_scan
                           -> hololens/depth (level virtual depth), camera info, TF
  depthimage_to_laserscan  -> /scan in frame 'hololens'
  slam_toolbox (optional)  -> uses config/hololens.yaml (base_frame hololens)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('hololens_ros2_bridge')

    run_dir = LaunchConfiguration('run_dir')
    rate = LaunchConfiguration('rate')
    loop = LaunchConfiguration('loop')
    rviz = LaunchConfiguration('rviz')
    slam = LaunchConfiguration('slam')
    live = LaunchConfiguration('live')
    host = LaunchConfiguration('host')

    band = {
        'min_height': -1.4,   # m below the depth camera (~0.3 m above floor)
        'max_height': 0.3,
        'min_range': 0.3,
        'max_range': 6.0,
        'hfov_deg': 100.0,
        'image_width': 400,
        'image_height': 5,
    }

    args = [
        DeclareLaunchArgument('run_dir', default_value='/home/mayooran/Documents/temp/run1'),
        DeclareLaunchArgument('rate', default_value='1.0'),
        DeclareLaunchArgument('loop', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('slam', default_value='false'),
        DeclareLaunchArgument('live', default_value='false'),
        DeclareLaunchArgument('host', default_value=''),
    ]

    replay = Node(
        package='hololens_ros2_bridge',
        executable='hololens_run_to_scan',
        name='hololens_run_to_scan',
        output='screen',
        parameters=[dict(band, run_dir=run_dir, sensor='longthrow', rate=rate, loop=loop)],
        condition=UnlessCondition(live),
    )

    live_node = Node(
        package='hololens_ros2_bridge',
        executable='hololens_live_scan',
        name='hololens_live_scan',
        output='screen',
        parameters=[dict(band, host=host,
                         hl2ss_path='/home/mayooran/Documents/project_hl2ss/codes')],
        condition=IfCondition(live),
    )

    depth_to_scan = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depth_image_to_laserscan',
        output='screen',
        remappings=[
            ('depth', 'hololens/depth'),
            ('depth_camera_info', 'hololens/depth_cameraInfo'),
        ],
        parameters=[{
            'output_frame': 'hololens',
            'scan_height': 1,
            'scan_time': 0.2,      # long throw is 5 FPS
            'range_min': 0.3,
            'range_max': 6.0,
        }],
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(pkg_share, 'rviz', 'hololens.rviz')],
        condition=IfCondition(rviz),
    )

    slam_toolbox = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('slam_toolbox'),
                         'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': 'false',
            'slam_params_file': os.path.join(pkg_share, 'config', 'hololens.yaml'),
        }.items(),
        condition=IfCondition(slam),
    )

    return LaunchDescription(args + [replay, live_node, depth_to_scan, slam_toolbox])
    # return LaunchDescription(args + [replay, live_node, depth_to_scan, rviz_node, slam_toolbox])