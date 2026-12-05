"""Stingray recording stack: continuous MAIN bag (small topics) plus the
wr_event_bag event ring (heavy OAK-D topics, written only around events).

Main bag   -> /home/ubuntu/bag_files/main_<stamp>    runs the whole session
Event ring -> /home/ubuntu/bag_files/events_<stamp>  ~15 s snapshots, 10 s before
              an event and 5 s after

Run alongside stingray.launch.py + rtabmap.launch.py:
    ros2 launch articubot_one stingray_bags.launch.py
Manual snapshot during a drive (when something looks wrong):
    ros2 service call /event_bag/save std_srvs/srv/Trigger
"""

import os
from datetime import datetime

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

BAG_DIR = '/home/ubuntu/bag_files'

# Small, always-recorded topics: enough to replay a run and diagnose
# loop closures (/rtabmap/info), odometry truth (wheel odom vs EKF vs IMU
# vs scan), and commanded-vs-actual motion.
MAIN_TOPICS = [
    '/tf', '/tf_static',
    '/scan',
    '/imu/data',
    '/diff_cont/odom',
    '/odometry/local',
    '/diff_cont/cmd_vel',
    '/rtabmap/info',
    '/rosout',
    '/stills/oak_rgb_image_rect_compressed',
]

# Heavy topics: memory ring only, written for ~15 s around an event.
# /tf + /tf_static repeated here so each event bag is readable standalone.
RING_TOPICS = [
    '/oak/rgb/image_rect/compressed',
    '/oak/stereo/image_raw',
    '/oak/rgb/camera_info',
    '/tf', '/tf_static',
]

STILLS_TOPICS = ['/oak/rgb/image_rect/compressed']


def generate_launch_description():
    stamp = datetime.now().strftime('%Y%m%d-%H%M%S')

    main_bag = ExecuteProcess(
        cmd=['ros2', 'bag', 'record',
             '-o', os.path.join(BAG_DIR, f'main_{stamp}')] + MAIN_TOPICS,
        output='screen',
    )

    event_ring = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('wr_event_bag'), 'launch', 'event_bag.launch.py'])),
        launch_arguments={
            'ring_topics': ' '.join(RING_TOPICS),
            'output': os.path.join(BAG_DIR, f'events_{stamp}'),
            'stills_topics': ' '.join(STILLS_TOPICS),
        }.items(),
    )

    return LaunchDescription([main_bag, event_ring])
