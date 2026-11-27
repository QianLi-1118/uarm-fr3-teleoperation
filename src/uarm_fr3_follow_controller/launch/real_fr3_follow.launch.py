"""Experimental FR3 launch; loads follower inactive. No hand or automatic motion."""
import ipaddress
import math
import os
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NS='/uarm_follow_real'

def launch_nodes(context):
    if os.environ.get('ROS_DOMAIN_ID') != '175' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('real mode requires isolated ROS_DOMAIN_ID=175 and ROS_LOCALHOST_ONLY=1')
    ip=LaunchConfiguration('robot_ip').perform(context)
    ipaddress.IPv4Address(ip)
    if LaunchConfiguration('arm_id').perform(context) != 'fr3':
        raise RuntimeError('only fr3 is supported')
    limit=float(LaunchConfiguration('max_relative_rad').perform(context))
    if not math.isfinite(limit) or not .21 <= limit <= 3.5:
        raise RuntimeError('max_relative_rad must be in [0.21, 3.5]')
    text=LaunchConfiguration('allowed_joints').perform(context)
    axes=[int(x) for x in text.split(',')]
    if not axes or len(axes)!=len(set(axes)) or any(x<1 or x>7 for x in axes):
        raise RuntimeError('allowed_joints must be unique axis numbers 1..7')
    path=Path(get_package_share_directory('franka_description'))/'robots/fr3/fr3.urdf.xacro'
    xml=xacro.process_file(str(path),mappings={'ros2_control':'true','arm_id':'fr3',
        'robot_ip':ip,'hand':'false','use_fake_hardware':'false'}).toxml()
    root=ET.fromstring(xml)
    plugins=[x.text for x in root.findall('.//ros2_control/hardware/plugin')]
    if plugins != ['franka_hardware/FrankaHardwareInterface']:
        raise RuntimeError(f'unexpected hardware plugin {plugins}')
    ips=[x.text for x in root.findall(".//ros2_control/hardware/param[@name='robot_ip']")]
    if ips != [ip]: raise RuntimeError(f'wrong generated robot IP: {ips}')
    # The spawner passes controller-specific parameters into the controller manager.
    params={NS+'/uarm_follower':{'ros__parameters':{'allow_real_hardware':True,
             'max_relative_rad':limit,'allowed_joints':axes}}}
    with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml',prefix='uarm_fr3_params_',delete=False) as f:
        yaml.safe_dump(params,f); follower_params=f.name
    config=str(Path(get_package_share_directory('uarm_fr3_follow_controller'))/'config/real.yaml')
    return [
        Node(package='robot_state_publisher',executable='robot_state_publisher',namespace=NS,
             parameters=[{'robot_description':xml}],output='screen'),
        Node(package='controller_manager',executable='ros2_control_node',namespace=NS,
             parameters=[{'robot_description':xml},config],output='screen',on_exit=Shutdown()),
        Node(package='controller_manager',executable='spawner',namespace=NS,
             arguments=['joint_state_broadcaster','--controller-manager',NS+'/controller_manager'],output='screen'),
        Node(package='controller_manager',executable='spawner',namespace=NS,
             arguments=['uarm_follower','--inactive','--param-file',follower_params,
                        '--controller-manager',NS+'/controller_manager'],output='screen'),
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip',default_value='192.168.3.1'),
        DeclareLaunchArgument('arm_id',default_value='fr3'),
        DeclareLaunchArgument('max_relative_rad',default_value='0.35'),
        DeclareLaunchArgument('allowed_joints',default_value='1'),
        OpaqueFunction(function=launch_nodes),
    ])
