"""Board side of the hardware-in-the-loop: simulator stereo -> hil_input -> stereo_yolo -> planner -> safety.

  source /opt/tros/humble/setup.bash && ros2 launch ~/parallax/launch/hil.launch.py
cam_height:=1.70 turns on the road-contact distance (1.70 m: the simulated car's camera; 0 = off, for any camera whose
height and level have not been measured).
Same middleware as the laptop (CycloneDDS, ROS_DOMAIN_ID=7). Link: Wi-Fi by default; over the USB-C cable add
dds:=cyclonedds_board_usb.xml. The car only moves with drive:=true.
model:=<file.bin> runs another detection model (default: the board's YOLO11m, 640x640).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


LANE_MODEL = os.path.expanduser('~/parallax_models/lanelines_bayese_320x176_nv12.bin')  # the lane-line network


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))

    def node(script, extra=(), **kw):
        return ExecuteProcess(
            cmd=['python3', os.path.join(here, '..', 'src', script), '--ros-args', '-p', 'use_sim_time:=true', *extra],
            output='screen',
            **kw,
        )

    return LaunchDescription(
        [
            DeclareLaunchArgument('yolo', default_value='true'),
            DeclareLaunchArgument('dds', default_value='cyclonedds_board.xml'),
            DeclareLaunchArgument('drive', default_value='false'),
            DeclareLaunchArgument('cam_height', default_value='0.0'),
            DeclareLaunchArgument(
                'model', default_value='/app/pydev_demo/models/yolo11m_detect_bayese_640x640_nv12_modified.bin'
            ),
            DeclareLaunchArgument(
                'steer', default_value='false'
            ),  # follow the lane (needs cam_lane_height: the camera's)
            DeclareLaunchArgument('lane_width', default_value='5.38'),  # from the map of the world being driven
            DeclareLaunchArgument('lane_cam_height', default_value='0.0'),
            DeclareLaunchArgument(
                'lane_model', default_value=LANE_MODEL if os.path.exists(LANE_MODEL) else 'none'
            ),  # copied by deploy.sh
            DeclareLaunchArgument(
                'use_lidar', default_value='true'
            ),  # front LiDAR guard (no effect if none is publishing)
            DeclareLaunchArgument(
                'use_odom', default_value='true'
            ),  # junction position from wheels + gyro (false: from steering commands)
            DeclareLaunchArgument('stop_line', default_value='false'),  # stop at a junction's stop line (needs steer)
            DeclareLaunchArgument('map_file', default_value='none'),  # the world's map (config/maps/<world>_map.json)
            DeclareLaunchArgument('route_from', default_value='none'),  # 'lane,offset': where the route starts
            DeclareLaunchArgument('route_to', default_value='none'),  # 'road,offset': its destination
            DeclareLaunchArgument(
                'signal_heads', default_value='none'
            ),  # the map's heads of the approach: 'ahead,left,height;...'
            DeclareLaunchArgument(
                'net_check_m', default_value='0.0'
            ),  # check near distances with StereoNet (run it too)
            SetEnvironmentVariable('ROS_DOMAIN_ID', '7'),
            SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
            SetEnvironmentVariable('CYCLONEDDS_URI', ['file://' + here + '/../config/', LaunchConfiguration('dds')]),
            node('hil_input_node.py'),
            # 0.35 m: nothing outside the simulated car can be nearer to its camera; narrows the stereo search 260 -> 66 px
            node(
                'stereo_yolo_node.py',
                extra=[
                    '-p',
                    'min_distance_m:=0.35',
                    '-p',
                    ['model:=', LaunchConfiguration('model')],
                    '-p',
                    ['lane_cam_height_m:=', LaunchConfiguration('lane_cam_height')],
                    '-p',
                    ['lane_width_m:=', LaunchConfiguration('lane_width')],
                    '-p',
                    ['lane_model:=', LaunchConfiguration('lane_model')],
                ],
                condition=IfCondition(LaunchConfiguration('yolo')),
            ),
            node(
                'planner_node.py',
                extra=[
                    '-p',
                    ['cam_height_m:=', LaunchConfiguration('cam_height')],
                    '-p',
                    ['steer:=', LaunchConfiguration('steer')],
                    '-p',
                    ['net_check_m:=', LaunchConfiguration('net_check_m')],
                    '-p',
                    ['stop_line:=', LaunchConfiguration('stop_line')],
                    '-p',
                    ['signal_heads:=', LaunchConfiguration('signal_heads')],
                    '-p',
                    ['map_file:=', LaunchConfiguration('map_file')],
                    '-p',
                    ['route_from:=', LaunchConfiguration('route_from')],
                    '-p',
                    ['route_to:=', LaunchConfiguration('route_to')],
                    '-p',
                    ['use_odom:=', LaunchConfiguration('use_odom')],
                    '-p',
                    ['use_lidar:=', LaunchConfiguration('use_lidar')],
                ],
                condition=IfCondition(LaunchConfiguration('drive')),
            ),
            node('odometry_node.py', condition=IfCondition(LaunchConfiguration('drive'))),
            node('safety_node.py', condition=IfCondition(LaunchConfiguration('drive'))),
        ]
    )
