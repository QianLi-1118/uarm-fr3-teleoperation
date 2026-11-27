"""Isolated FR3 fake hardware: this launch cannot connect to a real arm."""
import os
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import EmitEvent, Shutdown, TimerAction
from launch.events import Shutdown as ShutdownEvent
from launch_ros.actions import Node

NS = '/uarm_follow_fake_174'

def generate_launch_description():
    if os.environ.get('ROS_DOMAIN_ID') != '174' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Only isolated domain 174 and localhost are allowed')
    path = Path(get_package_share_directory('franka_description')) / 'robots/fr3/fr3.urdf.xacro'
    source = subprocess.check_output(['xacro', str(path), 'arm_id:=fr3', 'hand:=false',
        'ros2_control:=true', 'use_fake_hardware:=true', 'robot_ip:=127.0.0.1'], text=True)
    root = ET.fromstring(source)
    plugins = [x.text for x in root.findall('.//ros2_control/hardware/plugin')]
    if plugins != ['fake_components/GenericSystem']:
        raise RuntimeError(f'Refusing non-fake hardware: {plugins}')
    # Deliberately non-home initial posture, modified only in the generated fake XML.
    initial = [0.37, -0.55, 0.22, -1.5, 0.14, 1.4, 0.26]
    for i, q in enumerate(initial, 1):
        joint = root.find(f".//ros2_control/joint[@name='fr3_joint{i}']")
        joint.find("state_interface[@name='position']/param[@name='initial_value']").text = str(q)
        vel = joint.find("state_interface[@name='velocity']")
        ET.SubElement(vel, 'param', {'name':'initial_value'}).text = '0.0'
    xml = ET.tostring(root, encoding='unicode')
    config = str(Path(get_package_share_directory('uarm_fr3_follow_controller')) / 'config/fake.yaml')
    return LaunchDescription([
        TimerAction(period=120., actions=[EmitEvent(event=ShutdownEvent(reason='fake test deadline'))]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', namespace=NS,
             parameters=[{'robot_description': xml}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node', namespace=NS,
             parameters=[{'robot_description': xml}, config], output='screen',
             on_exit=Shutdown(reason='fake manager exited')),
        Node(package='controller_manager', executable='spawner', namespace=NS,
             arguments=['joint_state_broadcaster', '--controller-manager', NS+'/controller_manager'], output='screen'),
        Node(package='controller_manager', executable='spawner', namespace=NS,
             arguments=['uarm_follower', '--inactive', '--param-file', str(Path(get_package_share_directory('uarm_fr3_follow_controller')) / 'config/fake_single_axis.yaml'), '--controller-manager', NS+'/controller_manager'], output='screen'),
    ])
