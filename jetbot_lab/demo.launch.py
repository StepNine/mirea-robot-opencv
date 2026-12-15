import json
from pathlib import Path

import cv2
import numpy as np
from jinja2 import Environment, StrictUndefined
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start(context):
    read = lambda key: LaunchConfiguration(key).perform(context)
    scenarios = {'cross': (.76, .46, 0, -.065), 'dark': (.76, .46, 0, -.065), 'blue': (.76,0,0,0), 'static': (.76, 0, 0, 0), 'passing': (1.00, 0, 0, 0),
                 'approach': (1.18, 0, -.03, 0), 'empty': (9, 9, 0, 0), 'contact': (.04, 0, 0, 0)}
    x, y, vx, vy = scenarios[read('scenario')]
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    markers = []
    for ident, pose in enumerate(json.loads(Path(__file__).with_name('markers.json').read_text())):
        bits = cv2.aruco.drawMarker(dictionary, ident, 6)
        markers.append((np.argwhere(bits == 0).tolist(), pose))
    template = Path(__file__).with_name('arena.sdf.j2').read_text()
    output = Path(read('results')).resolve()
    output.mkdir(parents=True, exist_ok=True)
    world = output/'arena.sdf'
    if world.exists() or (output/'control.csv').exists():
        raise FileExistsError('Choose a fresh results directory')
    world.write_text(Environment(undefined=StrictUndefined).from_string(template).render(
        markers=markers, box_x=x, box_y=y, vx=vx, vy=vy, dark=read('scenario')=='dark',
        box_color='0.04 0.09 0.9' if read('scenario')=='blue' else '0.9 0.015 0.015'))
    topics = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock', '/jetbot/rgb@sensor_msgs/msg/Image[gz.msgs.Image',
              '/jetbot/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
              '/jetbot/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry', '/jetbot/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist']
    return [ExecuteProcess(cmd=['gz', 'sim', '-s', '--headless-rendering', str(world)], output='screen'),
            Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=[topics[1]], name='camera_bridge'),
            Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=topics[:1]+topics[2:]),
            Node(package='jetbot_lab', executable='control.py', parameters=[{'use_sim_time': True}],
                 arguments=[read('route'), read('pose'), read('results'), read('avoid'), read('model'), read('controller')], output='screen')]


def generate_launch_description():
    defaults = {'scenario': 'cross', 'route': 'line', 'pose': 'markers', 'avoid': 'off', 'model': 'none', 'controller': 'pursuit', 'results': 'jetbot-results'}
    return LaunchDescription([DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()] + [OpaqueFunction(function=start)])
