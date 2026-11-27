#!/usr/bin/python3
"""Exercise ROS message ingestion on localhost-only domain 176; never touches robot."""
import os
import threading
import time

if os.environ.get('ROS_DOMAIN_ID')!='176' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
    raise RuntimeError('only isolated domain 176 is allowed')
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
import record_fr3_d405 as rec

rclpy.init(); latest=rec.Latest(); reader=rec.TopicReader(latest); sender=Node('record_mock_publisher_only_domain176')
pubs={s:sender.create_publisher(JointState,topic,10) for s,topic in rec.TOPICS.items()}
executor=SingleThreadedExecutor();executor.add_node(reader);executor.add_node(sender)
t=threading.Thread(target=executor.spin,daemon=True);t.start()
try:
    end=time.monotonic()+2.5
    while time.monotonic()<end:
        for s,p in pubs.items():
            msg=JointState(); msg.header.stamp.sec=0
            if s=='gripper':msg.name=list(reversed(rec.FINGERS));msg.position=[.02,.01]
            else:msg.name=list(reversed(rec.NAMES));msg.position=list(reversed([.1*i for i in range(7)]))
            p.publish(msg)
        time.sleep(.01)
    now,data,errors=latest.snapshot()
    for s in rec.TOPICS:
        if data[s] is None or now-data[s][0]>rec.AGE_LIMIT_NS[s]:
            raise RuntimeError(f'{s} missing/stale: {errors[s]}')
    if abs(data['gripper'][1]-.03)>1e-9:raise RuntimeError('gripper width incorrect')
    if list(data['joint_state'][1]) != [.1*i for i in range(7)]:raise RuntimeError('joint reorder incorrect')
    print('PASS isolated ROS domain 176: all topics received, 7-axis reorder and two-finger width correct, monotonic freshness <50ms; ROS header timestamp zero ignored')
finally:
    executor.shutdown(timeout_sec=2);t.join(timeout=2);reader.destroy_node();sender.destroy_node();rclpy.try_shutdown()
