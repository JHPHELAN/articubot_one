#!/usr/bin/env python3
#
# Stingray Gazebo simulation in a model of the real house (2026-12-12).
#
# The world (assets/worlds/stingray_house.sdf) and the matching cleaned map
# (assets/maps/stingray_house_map.yaml) are built from the RTAB-Map keeper map by
# scripts/build_stingray_house_world.sh. Map frame = world frame: dock at (0,0) facing +x (East).
#
# Same pieces as stingray.launch.py use_sim_time:=true, but lighter by default:
#   rsp + stingray.drive (gz world headless, spawn at the dock, bridge, controllers, EKF, Rviz, joystick)
#   + stingray.localizers after 18 s:
#       amcl (default)  = localize against the whole cleaned house map (corrects wheel slip)
#       map_server_tf   = same map + static map->odom (no correction)
#       slam_toolbox    = map built from the simulated lidar as you drive
#   + Nav2 after 35 s only with nav:=true (it costs a lot of CPU on a small machine)
#   + the Gazebo 3D window (gz sim -g, layout config/gz_house_gui.config) only with gui:=true
#
# The launch starts its own joystick nodes -- do NOT also run joystick.launch.py.
# Run on LinuxBox in its own ROS domain so it can't mix with the real robot:
#   export ROS_DOMAIN_ID=11
#   ros2 launch articubot_one stingray_house_sim.launch.py [gui:=true] [nav:=true] [localizer_type:=slam_toolbox]
#
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter

from articubot_one.launch_utils.helpers import include_launch, delayed_include

PKG = 'articubot_one'
MODEL = 'stingray'


def generate_launch_description():

    share = get_package_share_directory(PKG)
    use_sim_time = 'true'
    common = {'namespace': '', 'use_sim_time': use_sim_time, 'robot_model': MODEL}

    rsp = include_launch(PKG, ['launch', 'rsp.launch.py'], common)

    # drive_sim.launch.py picks up robot_world / initial_* declared below
    drive = include_launch(PKG, ['robots', MODEL, 'launch', 'stingray.drive.launch.py'], common)

    localizers = include_launch(
        PKG, ['robots', MODEL, 'launch', 'stingray.localizers.launch.py'],
        dict(common, localizer_type=LaunchConfiguration('localizer_type'),
             map=LaunchConfiguration('map')))

    navigation = include_launch(PKG, ['launch', 'navigation.launch.py'], common,
                                condition=IfCondition(LaunchConfiguration('nav')))
    # Sim only: on a slow machine the sim clock stalls and Nav2 servers miss the lifecycle
    # manager's 4 s bond heartbeat -> "SERVER planner_server IS DOWN" and Nav2 shuts down.
    # Scoped, so the real robot's nav2_params.yaml is untouched.
    navigation = GroupAction(scoped=True, actions=[
        SetParameter(name='bond_timeout', value=30.0),
        navigation])

    # Gazebo 3D window attached to the headless server; needs the package share on the
    # resource path to find Stingray.stl (package://articubot_one/...)
    gz_gui = TimerAction(
        period=10.0,
        actions=[ExecuteProcess(
            cmd=['gz', 'sim', '-g', '--gui-config',
                 os.path.join(share, 'config', 'gz_house_gui.config')],
            additional_env={'GZ_SIM_RESOURCE_PATH': os.path.dirname(share)},
            output='screen',
            condition=IfCondition(LaunchConfiguration('gui')))])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value=use_sim_time),
        DeclareLaunchArgument('robot_world', default_value='stingray_house',
                              description='assets/worlds/<name>.sdf, or a full path without .sdf'),
        DeclareLaunchArgument('initial_x', default_value='0.0'),
        DeclareLaunchArgument('initial_y', default_value='0.0'),
        DeclareLaunchArgument('initial_yaw', default_value='0.0',
                              description='dock faces +x (East)'),
        DeclareLaunchArgument('localizer_type', default_value='amcl',
                              description='amcl = localize against the cleaned house map '
                                          '(corrects wheel slip); map_server_tf = same map + '
                                          'static map->odom (no correction); slam_toolbox = '
                                          'map built from the sim lidar'),
        DeclareLaunchArgument('map', default_value=os.path.join(
            share, 'assets', 'maps', 'stingray_house_map.yaml')),
        DeclareLaunchArgument('nav', default_value='false',
                              description='true = also start Nav2 (after 35 s)'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='true = also open the Gazebo 3D window'),
        rsp,
        drive,
        delayed_include(18.0, 'LOCALIZERS', localizers),
        delayed_include(35.0, 'NAVIGATION', navigation),
        gz_gui,
    ])
