#!/usr/bin/python3
"""Real D405 + synthetic ROS domain 176; temporary output, never commands robot."""
import os
import sys
import tempfile
import threading
import time
from pathlib import Path
if os.environ.get('ROS_DOMAIN_ID')!='176' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
    raise RuntimeError('requires localhost-only domain 176')
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import record_fr3_d405 as rec

real_os=os
class OsTestProxy:
    environ={'ROS_DOMAIN_ID':'175','ROS_LOCALHOST_ONLY':'1'}
    def __getattr__(self,key):return getattr(real_os,key)
# Only the recorder's guard sees the test value; the actual ROS middleware remains on domain 176.
rec.os=OsTestProxy()
orig_reader_init=rec.TopicReader.__init__
quit_pub=threading.Event()
def start_mock(self,latest):
    orig_reader_init(self,latest)
    def publish():
        node=Node('isolated_fake_fr3_for_record_test')
        pubs={s:node.create_publisher(JointState,topic,10) for s,topic in rec.TOPICS.items()}
        try:
            i=0
            while not quit_pub.is_set() and rclpy.ok():
                for source,pub in pubs.items():
                    msg=JointState()
                    if source=='gripper':msg.name=rec.FINGERS; msg.position=[.01,.01+(i%10)*.0001]
                    else:msg.name=rec.NAMES; msg.position=[.01*j for j in range(7)]
                    pub.publish(msg)
                i+=1;time.sleep(.01)
        finally:node.destroy_node()
    threading.Thread(target=publish,daemon=True).start()
rec.TopicReader.__init__=start_mock
orig_wait=cv2.waitKey
start=time.monotonic(); next_key=0
schedule=[(3.0,ord(' ')),(8.0,ord(' ')),(10.0,ord('s')),(12.0,ord('q'))]
def automatic_keys(ms):
    global next_key
    orig_wait(ms)
    if next_key<len(schedule) and time.monotonic()-start>=schedule[next_key][0]:
        key=schedule[next_key][1];next_key+=1;return key
    return 255
rec.cv2.waitKey=automatic_keys
try:
    with tempfile.TemporaryDirectory(prefix='fr3_record_synthetic_') as temp:
        sys.argv=['record_fr3_d405.py','--task','synthetic integration test','--output',temp,'--fps','20']
        result=rec.main();quit_pub.set()
        paths=list(Path(temp).glob('data/chunk-*/episode_*.parquet'))
        print('TEST temporary valid episodes',paths,flush=True)
        if result or len(paths)!=1:raise RuntimeError('synthetic recording failed or was rejected')
        import json
        import pandas as pd
        meta=json.loads((Path(temp)/'meta/episodes.jsonl').read_text().splitlines()[0]);arr=pd.read_parquet(paths[0])
        if meta['anomaly_frame_count'] or len(arr)<50:
            raise RuntimeError(f'synthetic validation failed: {meta}')
        if not all(len(row)==8 for column in ('action','observation.state') for row in arr[column]):
            raise RuntimeError('incorrect array dimensions')
        print(f'PASS real dual D405 + synthetic ROS domain 176: {meta["length"]} frame pairs; 8D state/action, anomalies={meta["anomaly_frame_count"]}, max_skew_ms={meta["max_skew_ms"]:.2f}; temporary files removed',flush=True)
finally:
    quit_pub.set()
