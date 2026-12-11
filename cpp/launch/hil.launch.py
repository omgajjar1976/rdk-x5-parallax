"""Board side of the hardware-in-the-loop, C++: the same arguments, topics and parameters as launch/hil.launch.py, with
the nodes composed into one multi-threaded container (images are passed between them without copies).

  source /opt/tros/humble/setup.bash && source ~/parallax/cpp_build/env.sh
  ros2 launch ~/parallax/cpp/launch/hil.launch.py drive:=true
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

CONTAINER = 'parallax_container'


def number(name):
    return ParameterValue(LaunchConfiguration(name), value_type=float)


def flag(name):
    return ParameterValue(LaunchConfiguration(name), value_type=bool)


def component(plugin, name, parameters=None):
    return ComposableNode(
        package='parallax_car',
        plugin=f'parallax::{plugin}',
        name=name,
        parameters=[{'use_sim_time': True, **(parameters or {})}],
        extra_arguments=[{'use_intra_process_comms': True}],
    )


def load(nodes, argument=None):
    condition = IfCondition(LaunchConfiguration(argument)) if argument else None
    return LoadComposableNodes(target_container=CONTAINER, composable_node_descriptions=nodes, condition=condition)


LANE_MODEL = os.path.expanduser('~/parallax_models/lanelines_bayese_320x176_nv12.bin')


def generate_launch_description():
    config = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'config')
    arguments = [
        ('yolo', 'true'),
        ('dds', 'cyclonedds_board.xml'),
        ('drive', 'false'),
        ('cam_height', '0.0'),
        ('model', '/app/pydev_demo/models/yolo11m_detect_bayese_640x640_nv12_modified.bin'),
        ('steer', 'false'),
        (
            'lane_model',
            LANE_MODEL if os.path.exists(LANE_MODEL) else 'none',
        ),  # the lane-line network (copied by deploy.sh)
        ('lane_cam_height', '0.0'),
        ('lane_blackout', 'none'),  # test hook: 'from,to' sim seconds without a camera lane
        ('lane_width', '5.38'),  # from the map of the world being driven
        ('use_lidar', 'true'),
        ('use_odom', 'true'),
        ('stop_line', 'false'),
        ('map_file', 'none'),  # the world's map (config/maps/<world>_map.json)
        ('route_from', 'none'),  # 'lane,offset': where the route starts
        ('route_to', 'none'),  # 'road,offset': its destination
        ('lane_change', 'false'),  # change lanes on a road for a turn (needs the side LiDAR of the simulated car)
        ('signal_heads', 'none'),  # the map's heads of the approach: 'ahead,left,height;...'
        ('net_check_m', '0.0'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(name, default_value=value) for name, value in arguments]
        + [
            SetEnvironmentVariable('ROS_DOMAIN_ID', '7'),
            SetEnvironmentVariable('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp'),
            SetEnvironmentVariable('CYCLONEDDS_URI', ['file://' + config + '/', LaunchConfiguration('dds')]),
            ComposableNodeContainer(
                name=CONTAINER,
                namespace='',
                package='rclcpp_components',
                executable='component_container_mt',
                output='screen',
            ),
            load([component('HilInputNode', 'hil_input')]),
            load(
                [
                    component(
                        'StereoYoloNode',
                        'stereo_yolo',
                        {
                            'min_distance_m': 0.35,  # nothing outside the simulated car is nearer to its camera
                            'model': LaunchConfiguration('model'),
                            'lane_model': LaunchConfiguration('lane_model'),
                            'lane_cam_height_m': number('lane_cam_height'),
                            'lane_width_m': number('lane_width'),
                            'lane_blackout': ParameterValue(LaunchConfiguration('lane_blackout'), value_type=str),
                        },
                    )
                ],
                'yolo',
            ),
            load(
                [
                    component(
                        'PlannerNode',
                        'planner',
                        {
                            'cam_height_m': number('cam_height'),
                            'steer': flag('steer'),
                            'net_check_m': number('net_check_m'),
                            'stop_line': flag('stop_line'),
                            'signal_heads': ParameterValue(LaunchConfiguration('signal_heads'), value_type=str),
                            'map_file': ParameterValue(LaunchConfiguration('map_file'), value_type=str),
                            'route_from': ParameterValue(LaunchConfiguration('route_from'), value_type=str),
                            'route_to': ParameterValue(LaunchConfiguration('route_to'), value_type=str),
                            'lane_change': flag('lane_change'),
                            'use_odom': flag('use_odom'),
                            'use_lidar': flag('use_lidar'),
                        },
                    ),
                    component('OdometryNode', 'odometry'),
                    component('SafetyNode', 'safety'),
                ],
                'drive',
            ),
        ]
    )
