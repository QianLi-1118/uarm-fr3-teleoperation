#!/usr/bin/python3
"""Exercise trajectory/watchdog on GenericSystem; does not simulate robot dynamics."""
import os
import time
import xml.etree.ElementTree as ET
import rclpy
from rcl_interfaces.srv import GetParameters
from fault_injection import Probe, INITIAL


def main():
    if os.environ.get('ROS_DOMAIN_ID')!='174' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('requires isolated fake domain 174')
    rclpy.init(); p=Probe()
    try:
        if not p.params.wait_for_service(timeout_sec=10) or not p.switch.wait_for_service(timeout_sec=10):
            raise RuntimeError('controller manager unavailable')
        request=GetParameters.Request();request.names=['robot_description']
        future=p.params.call_async(request);p.wait(future.done,5,'description')
        xml=future.result().values[0].string_value
        plugins=[x.text for x in ET.fromstring(xml).findall('.//ros2_control/hardware/plugin')]
        if plugins!=['fake_components/GenericSystem']:
            raise RuntimeError(f'refusing non-fake hardware: {plugins}')
        p.wait(lambda:p.q is not None and p.pub.get_subscription_count()>0,10,'fake state')
        if max(abs(a-b) for a,b in zip(p.q,INITIAL))>1e-4:
            raise RuntimeError(f'unexpected fake initial pose: {p.q}')
        p.change(True);p.wait_stop()
        print('PASS: activation latch, no initial-pose jump; no-command timeout')
        p.change(False)
        for cycle in range(2):
            p.activate_stream();p.goal=p.q[:];p.goal[0]+=0.10
            p.trace.clear();p.spin_for(.6)
            if not p.trace or max(row[1][0] for row in p.trace)<INITIAL[0]+.003:
                raise RuntimeError('trajectory did not advance')
            if max(abs(row[1][i]-INITIAL[i]) for row in p.trace for i in range(1,7))>.001:
                raise RuntimeError('inactive trajectory axes changed')
            p.publish_enabled=False;p.wait(lambda:p.status==3,4,'watchdog stop')
            p.spin_for(.15)
            if not p.trace or abs(p.trace[-1][2][0])>.002:
                raise RuntimeError('trajectory has not stopped')
            print(f'PASS: cycle {cycle+1} single-axis trajectory and timeout stop')
            p.change(False)
        print('NOTE: GenericSystem mirrors no effort-driven motion; this does not verify physical following.')
    finally:
        p.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
