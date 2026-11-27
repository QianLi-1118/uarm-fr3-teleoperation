#!/usr/bin/python3
"""Verify per-axis authorization and relative envelope with fake hardware."""
import os
import xml.etree.ElementTree as ET
import rclpy
from rcl_interfaces.srv import GetParameters
from fault_injection import Probe, INITIAL

def main():
    if os.environ.get('ROS_DOMAIN_ID')!='174' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        raise RuntimeError('isolated fake domain required')
    rclpy.init(); p=Probe()
    try:
        if not p.params.wait_for_service(timeout_sec=10) or not p.switch.wait_for_service(timeout_sec=10):
            raise RuntimeError('fake manager missing')
        req=GetParameters.Request(); req.names=['robot_description']
        future=p.params.call_async(req); p.wait(future.done,5,'description')
        plugins=[x.text for x in ET.fromstring(future.result().values[0].string_value).findall('.//ros2_control/hardware/plugin')]
        if plugins != ['fake_components/GenericSystem']: raise RuntimeError(f'refusing hardware: {plugins}')
        p.wait(lambda:p.q is not None and p.pub.get_subscription_count()>0,10,'joints')
        initial=p.q[:]
        if initial != INITIAL: raise RuntimeError(f'wrong initial posture {initial}')
        p.goal=initial[:]; p.goal[0]+=.10; p.publish_enabled=True
        p.change(True)
        p.wait_stop()
        if max(abs(a-b) for a,b in zip(p.q,initial))>1e-9:
            raise RuntimeError('controller moved on a mismatched first target')
        print('PASS mismatched first target triggers stop without motion',flush=True)
        p.publish_enabled=False; p.change(False)
        p.activate_stream()
        p.goal=initial[:]; p.goal[0]+=.35; p.goal[1]+=.30
        p.spin_for(3.0)
        plus=p.q[:]
        if abs(plus[0]-(initial[0]+.15))>.02: raise RuntimeError(f'inner limit not reached: {plus}')
        if abs(plus[1]-initial[1])>1e-9: raise RuntimeError(f'disallowed axis moved: {plus}')
        p.goal=initial[:]; p.goal[0]-=.35; p.goal[1]-=.30
        p.spin_for(3.5)
        minus=p.q[:]
        if minus[0]>=initial[0]-.05 or abs(minus[1]-initial[1])>1e-9:
            raise RuntimeError(f'invalid reverse or second axis moved: {minus}')
        p.publish_enabled=False; p.wait_stop()
        peak=max(abs(row[1][0]-initial[0]) for row in p.trace)
        other=max(abs(row[1][1]-initial[1]) for row in p.trace)
        if peak>.35 or other>1e-9: raise RuntimeError(f'limits violated peak={peak} other={other}')
        print(f'PASS axis1 only: q1 {initial[0]:.5f} -> {plus[0]:.5f} -> {minus[0]:.5f}; max |relative q1| {peak:.5f} <= 0.35 rad',flush=True)
        print(f'PASS disallowed axis2 target ±0.30 rad: max commanded change {other:.8f} rad',flush=True)
        print('PASS fake controller single-axis parameter configured through the spawner parameter file',flush=True)
    finally:
        p.destroy_node(); rclpy.try_shutdown()

if __name__=='__main__': main()
