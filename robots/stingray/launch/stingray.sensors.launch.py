from launch import LaunchDescription
from launch.actions import TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from articubot_one.launch_utils.helpers import include_launch

#
# Launch description for Stingray robot sensors.
# Sensors are robot-specific, so keep them in a separate launch file.
#

def generate_launch_description():

    package_name = 'articubot_one'

    robot_model = 'stingray'  # static per robot type

    # Allow the including launch file to set a namespace via a launch-argument
    namespace = LaunchConfiguration('namespace', default='')

    # Keep interface compatible with being included from stingray.launch.py
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')

    # LiDAR node (LDROBOT LD19) — Sergei's driver: https://github.com/slgrobotics/ldlidar_sl_ros2
    # (switched 2026-11-30 from dead ldrobotSensorTeam/ldlidar_ros2). Docs:
    # https://github.com/slgrobotics/robots_bringup/blob/main/Docs/Sensors/LD14.md
    # Block structure follows Sergei's Seggy launch (2026-12-08, issue #3 fixes); values are Stormy's.
    ldlidar_node = Node(
            package='ldlidar_sl_ros2',
            namespace=namespace,
            executable='ldlidar_sl_ros2_node',
            name='ldlidar_publisher',
            output='screen',
            respawn=True,
            respawn_delay=10,
            parameters=[
                {'use_sim_time': use_sim_time},
                {'product_name': 'LDLiDAR_LD14P'},  # LDLiDAR_LD14P setting works for our LD19 LIDAR
                {'laser_scan_topic_name': 'scan'},
                {'range_min': 0.1},
                {'range_max': 12.0},
                {'beam_count_tolerance': 30},  # our LD19 settles ~5 beams off its warm-up average; default 5 drops every scan
                {'point_cloud_2d_topic_name': 'pointcloud2d'},
                {'frame_id': 'base_laser'},  # Changed from 'laser_frame' to match URDF
                {'port_name': '/dev/ldlidar'},  # Persistent device name via udev rules
                {'serial_baudrate': 230400},  # LD-19 has 230400 baud rate
                {'limit_scan_rate': 0.0},  # 0.0 = publish every revolution (~10 Hz); default 6.0 would throttle!
                {'laser_scan_dir': True},
                {'enable_angle_crop_func': False},
                # {'angle_crop_min': 135.0},
                # {'angle_crop_max': 225.0},
                {'min_intensity': 0},  # drop weak returns above 0 if scan gets noisy
                {'do_filtering': False},  # SDK NearFilter OFF: blanked ~70% of our real returns (bench A/B 12-08)
                {'do_triplets': False}  # no beam merging
            ]
    )

    # BNO085 IMU config is robot-specific.
    bno085_config = PathJoinSubstitution([
        FindPackageShare(package_name),
        'robots', robot_model, 'config', 'bno085_i2c.yaml'
    ])
    
    bno085_driver_node = Node(
        package='bno08x_driver',
        namespace=namespace,
        executable='bno08x_driver',
        name='bno08x_driver',
        output='screen',
        respawn=True,
        respawn_delay=4,
        parameters=[bno085_config],
        remappings=[("imu", "imu/data")]
    )

    # Delay first start so the BNO085 SH-2 sensor hub finishes booting before we open I2C
    # and issue enable_report() calls. Otherwise ROTATION_VECTOR/GYROSCOPE enables can race
    # sensor-hub boot-complete and only ACCELEROMETER ends up streaming (imu_received_flag_=0x02).
    bno085_delayed = TimerAction(period=2.0, actions=[bno085_driver_node])

    # Run EKF first so odom->base_link is stable before SLAM/localization.
    ekf_imu_odom = include_launch(
        package_name,
        ['launch', 'ekf_imu_odom.launch.py'],
        {
            'use_sim_time': use_sim_time,
            'robot_model': robot_model,
            'namespace': namespace
        }
    )

    oakd_config = PathJoinSubstitution([
        FindPackageShare(package_name),
        'robots', robot_model, 'config', 'oakd_nav_slim.yaml'
    ])

    # OAK-D camera driver (DepthAI ROS driver) publishes image topics.
    # 2026-06-14: pointcloud re-enabled after fix (RGB->400P to match stereo,
    # and switched to depth-only PointCloudXyzNode in oakd.launch.py).
    oakd_launch = include_launch(
        package_name,
        ['launch', 'oakd.launch.py'],
        {
            'namespace': namespace,
            'parent_frame': 'oakd_front_panel',
            'params_file': oakd_config,
            'enable_color': 'true',
            'enable_infra1': 'false',
            'enable_infra2': 'false',
            'rectify_rgb': 'true',
            'pointcloud.enable': 'true'
        }
    )

    # 2026-05-07: oak_scan disabled. Single 9cm horizontal slice was redundant with oak_points
    # volumetric source. Saves CPU on the Pi. Re-enable by un-commenting and adding to LaunchDescription.
    # oak_scan_node = Node(
    #     package='depthimage_to_laserscan',
    #     executable='depthimage_to_laserscan_node',
    #     name='oak_depth_to_scan',
    #     namespace=namespace,
    #     output='screen',
    #     parameters=[{
    #         'scan_height': 1,
    #         'range_min': 0.05,
    #         'range_max': 4.0,
    #         'output_frame': 'oakd_front_panel',
    #     }],
    #     remappings=[
    #         ('depth', '/oak/stereo/image_raw'),
    #         ('depth_camera_info', '/oak/stereo/camera_info'),
    #         ('scan', '/oak/scan'),
    #     ]
    # )

    return LaunchDescription([
        ldlidar_node,
        bno085_delayed,
        ekf_imu_odom,
        oakd_launch,
    ])
