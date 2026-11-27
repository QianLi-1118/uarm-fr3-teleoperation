#!/usr/bin/python3
"""Fault injection against an explicitly verified GenericSystem only."""
import os
import time
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from controller_manager_msgs.srv import SwitchController
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, UInt8

NS = '/uarm_follow_fake_174'
NAMES = [f'fr3_joint{i}' for i in range(1, 8)]
INITIAL = [0.37, -0.55, 0.22, -1.5, 0.14, 1.4, 0.26]
LO = [-2.7437, -1.7837, -2.9007, -3.0421, -2.8065, 0.5445, -3.0159]
HI = [2.7437, 1.7837, 2.9007, -0.1518, 2.8065, 4.5169, 3.0159]

class Probe(Node):
    def __init__(self):
        super().__init__('fr3_fake_fault_probe')
        self.q = None
        self.status = None
        self.history = []
        self.trace = []
        self.goal = INITIAL[:]
        self.publish_enabled = False
        self.pub = self.create_publisher(JointState, NS+'/uarm_follower/target', 10)
        self.stop = self.create_publisher(Empty, NS+'/uarm_follower/stop', 10)
        self.create_subscription(JointState, NS+'/joint_states', self.on_q, 50)
        self.create_subscription(UInt8, NS+'/uarm_follower/state', self.on_status, 10)
        self.create_subscription(JointState, NS+'/uarm_follower/trajectory', self.on_trace, 100)
        self.switch = self.create_client(SwitchController, NS+'/controller_manager/switch_controller')
        self.params = self.create_client(GetParameters, NS+'/controller_manager/get_parameters')
        self.timer = self.create_timer(.02, self.tick)

    def on_q(self, msg):
        if all(n in msg.name for n in NAMES):
            by_name = dict(zip(msg.name, msg.position))
            self.q = [by_name[n] for n in NAMES]

    def on_status(self, msg):
        self.status = msg.data
        self.history.append((time.monotonic(), msg.data))

    def on_trace(self, msg):
        self.trace.append((msg.header.stamp.sec + msg.header.stamp.nanosec/1e9,
                           list(msg.position), list(msg.velocity), list(msg.effort)))

    def tick(self):
        if self.publish_enabled:
            self.publish_goal()

    def publish_goal(self, old=False, future=False, repeat=False):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        if old:
            msg.header.stamp.sec -= 1
        if future:
            msg.header.stamp.sec += 1
        if repeat:
            msg.header.stamp = self.last_sent_stamp
        msg.name = NAMES
        msg.position = self.goal
        self.pub.publish(msg)
        self.last_sent_stamp = msg.header.stamp

    def spin_for(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=.01)

    def wait(self, pred, seconds, what):
        end = time.monotonic()+seconds
        while time.monotonic()<end and not pred():
            rclpy.spin_once(self, timeout_sec=.01)
        if not pred():
            raise RuntimeError(f'timeout waiting for {what}: status={self.status}, q={self.q}')

    def change(self, activate):
        req = SwitchController.Request()
        req.activate_controllers = ['uarm_follower'] if activate else []
        req.deactivate_controllers = [] if activate else ['uarm_follower']
        req.strictness = SwitchController.Request.STRICT
        req.activate_asap = True
        req.timeout.sec = 3
        future = self.switch.call_async(req)
        self.wait(future.done, 5, 'switch response')
        if future.exception() or not future.result().ok:
            raise RuntimeError(f'controller switch failed: {future.exception()}')

    def activate_stream(self):
        self.goal = self.q[:]
        self.publish_enabled = True
        self.change(True)
        self.wait(lambda: self.status == 1, 3, 'tracking')

    def wait_stop(self):
        self.wait(lambda: self.status == 3, 4, 'stopped fault')
        before = self.q[:]
        self.spin_for(.25)
        if max(abs(a-b) for a, b in zip(before, self.q)) > .001:
            raise RuntimeError('position failed to hold after deceleration')
        return before

def main():
    if os.environ.get('ROS_DOMAIN_ID') != '174' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('isolated fake domain required')
    rclpy.init()
    p = Probe()
    try:
        if not p.params.wait_for_service(timeout_sec=10) or not p.switch.wait_for_service(timeout_sec=10):
            raise RuntimeError('controller manager services unavailable')
        req = GetParameters.Request(); req.names = ['robot_description']
        future = p.params.call_async(req)
        p.wait(future.done, 5, 'robot description')
        xml = future.result().values[0].string_value
        plugins = [x.text for x in ET.fromstring(xml).findall('.//ros2_control/hardware/plugin')]
        if plugins != ['fake_components/GenericSystem']:
            raise RuntimeError(f'refusing non-fake hardware: {plugins}')
        p.wait(lambda: p.q is not None and p.pub.get_subscription_count()>0 and p.stop.get_subscription_count()>0, 10, 'fake joints and subscriptions')
        if max(abs(a-b) for a,b in zip(p.q, INITIAL)) > .0001:
            raise RuntimeError(f'incorrect fake initial posture {p.q}')
        start = p.q[:]
        p.change(True)
        p.wait_stop()
        if max(abs(a-b) for a,b in zip(p.q, start))>.0001:
            raise RuntimeError('activation moved from current pose')
        print('PASS startup latch: non-home q=', start, 'unchanged when activated without commands', flush=True)
        p.change(False)

        p.activate_stream()
        p.goal = p.q[:]; p.goal[0] += .35
        remote_goal = p.goal[0]
        p.spin_for(.70)
        before = p.q[:]
        if not .003 < before[0]-start[0] < .35:
            raise RuntimeError(f'no bounded single-axis following: start={start[0]} before={before[0]}')
        if max(abs(before[i]-start[i]) for i in range(1,7)) > .001:
            raise RuntimeError('other axes moved')
        p.publish_enabled=False
        last = time.monotonic()
        p.wait_stop()
        stopped = p.q[:]
        if stopped[0] >= remote_goal - .05:
            raise RuntimeError(f'deceleration reached remote target: stopped={stopped[0]}, goal={remote_goal}')
        fault_events=[t for t,s in p.history if t>=last and s in (2,3)]
        if not fault_events or not .09 <= fault_events[0]-last <= .25:
            raise RuntimeError(f'watchdog event outside tolerance: {fault_events} {last}')
        p.publish_enabled=True
        p.spin_for(.45)
        if abs(p.q[0]-stopped[0])>.001:
            raise RuntimeError('automatically resumed after timeout')
        print(f'PASS follow/timeout: q1={start[0]:.5f}->{before[0]:.5f}->{stopped[0]:.5f}, remote={remote_goal:.5f}; watchdog observed {1000*(fault_events[0]-last):.1f} ms; no auto-resume', flush=True)
        p.publish_enabled=False; p.change(False)

        for cycle in range(2):
            p.activate_stream()
            restart = p.q[:]
            p.goal = restart[:]; p.goal[0] -= .35
            remote_goal = p.goal[0]
            p.spin_for(.45)
            if p.q[0] >= restart[0]-.001:
                raise RuntimeError(f'cycle {cycle}: no following')
            p.stop.publish(Empty())
            p.wait_stop()
            qstop = p.q[0]
            if qstop <= remote_goal + .05:
                raise RuntimeError(f'explicit stop reached remote target: stopped={qstop}, goal={remote_goal}')
            p.spin_for(.25)
            if abs(p.q[0]-qstop)>.001:
                raise RuntimeError('resumed after explicit stop')
            print(f'PASS explicit stop/restart cycle {cycle+1}: {restart[0]:.5f}->{qstop:.5f}; held despite fresh targets', flush=True)
            p.publish_enabled=False; p.change(False)

        p.activate_stream()
        p.publish_enabled=False
        p.publish_goal(old=True)
        p.wait_stop()
        print('PASS stale timestamp triggers latched stop', flush=True)
        p.change(False)

        for kind in ('future', 'repeat', 'out_of_bounds', 'nan'):
            p.activate_stream()
            p.publish_enabled=False
            if kind == 'out_of_bounds':
                p.goal[0] = 3.0
            if kind == 'nan':
                p.goal[0] = float('nan')
            p.publish_goal(future=kind == 'future', repeat=kind == 'repeat')
            p.wait_stop()
            print(f'PASS {kind} command triggers latched stop', flush=True)
            p.change(False)

        if len(p.trace)<50:
            raise RuntimeError(f'not enough trajectory samples: {len(p.trace)}')
        if any(not LO[i] < q < HI[i] for _, pos, _, _ in p.trace for i,q in enumerate(pos)):
            raise RuntimeError('trajectory position outside FR3 description limits')
        maxv=max(abs(x) for _,_,v,_ in p.trace for x in v)
        maxa=max(abs(x) for _,_,_,a in p.trace for x in a)
        jerks=[]
        for prev, cur in zip(p.trace,p.trace[1:]):
            dt=cur[0]-prev[0]
            if .005 < dt < .05:
                jerks.extend(abs(a-b)/dt for a,b in zip(cur[3],prev[3]))
        maxj=max(jerks,default=0.)
        if maxv>.1501 or maxa>.3001 or maxj>1.20:
            raise RuntimeError(f'trajectory limits exceeded v={maxv} a={maxa} j={maxj}')
        print(f'PASS position and fake telemetry limits: max |v|={maxv:.5f} rad/s, |a|={maxa:.5f} rad/s², sampled |jerk|={maxj:.5f} rad/s³; {len(p.trace)} samples', flush=True)
        print('Fake hardware only; joint states directly track commands, not physical dynamics.', flush=True)
    finally:
        p.destroy_node(); rclpy.try_shutdown()

if __name__=='__main__':
    main()
