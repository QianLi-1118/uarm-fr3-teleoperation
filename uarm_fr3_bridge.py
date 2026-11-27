#!/usr/bin/python3
"""Experimental U-Arm/FR3 bridge. Real mode requires separate validation."""
import argparse
import math
import os
from pathlib import Path
import select
import signal
import statistics
import sys
import termios
import threading
import time
import tty
import traceback
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
if (ROOT / '.shadow_deps').is_dir():
    sys.path.insert(0, str(ROOT / '.shadow_deps'))
import serial
import yaml
import rclpy
from controller_manager_msgs.srv import ListControllers, ListHardwareInterfaces, SwitchController
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, UInt8
from rclpy.action import ActionClient

NAMES = [f'fr3_joint{i}' for i in range(1, 8)]
LO = [-2.7437,-1.7837,-2.9007,-3.0421,-2.8065,0.5445,-3.0159]
HI = [ 2.7437, 1.7837, 2.9007,-0.1518, 2.8065,4.5169, 3.0159]


def load_settings(path):
    with open(path, encoding='utf-8') as file:
        cfg = yaml.safe_load(file)
    axes = cfg['axes']
    if len(axes) != 7 or [x['axis'] for x in axes] != list(range(1, 8)):
        raise ValueError('config must contain axes 1..7 in order')
    ids = [x['servo_id'] for x in axes]
    signs = [x['fr3_sign'] for x in axes]
    scales = [x['rad_per_unit'] for x in axes]
    if len(set(ids)) != 7 or any(type(i) is not int or not 0 <= i <= 999 for i in ids):
        raise ValueError('servo IDs must be unique integers')
    if any(s not in (-1,1) for s in signs):
        raise ValueError('axis signs must be +1 or -1')
    if any(not isinstance(s,(float,int)) or not math.isfinite(s) or s <= 0 for s in scales):
        raise ValueError('scale must be a positive finite rad/raw value')
    return cfg['device']['port'], int(cfg['device']['baud']), ids, signs, scales


def relative_target(raw, reference, q0, signs, scales, active, deadband=0.01, max_relative=0.35):
    target = []
    for i in range(7):
        delta = signs[i]*scales[i]*(raw[i]-reference[i]) if i+1 in active else 0.0
        # Continuous deadband: exactly zero inside; no step at the boundary.
        delta = math.copysign(max(0.0, abs(delta)-deadband), delta)
        delta = max(-max_relative, min(max_relative, delta))
        target.append(q0[i]+delta)
    return target


def parse_active(text):
    try:
        axes = {int(x) for x in text.split(',')}
    except ValueError as exc:
        raise argparse.ArgumentTypeError('axes must be e.g. 1 or 1,2,3') from exc
    if not axes or not axes.issubset(set(range(1,8))):
        raise argparse.ArgumentTypeError('active joints must be between 1 and 7')
    return axes


def median_frame(frames):
    return [statistics.median(row[i] for row in frames) for i in range(7)]


class SerialReader:
    def __init__(self, port, baud, ids, jump, gripper_id=None):
        self.port_name, self.baud, self.ids, self.jump = port, baud, ids, jump
        self.gripper_id = gripper_id
        self.gripper_raw = None
        self.lock = threading.Lock()
        self.quit = threading.Event()
        self.opened = threading.Event()
        self.data = None
        self.error = None
        self.history = []
        self.thread = threading.Thread(target=self.run, name='uarm-serial-reader', daemon=True)

    def start(self):
        self.thread.start()

    def run(self):
        import re
        previous = None
        recent = []
        try:
            with serial.Serial(self.port_name, self.baud, timeout=.07, write_timeout=.07, exclusive=True) as port:
                self.opened.set()
                while not self.quit.is_set():
                    start = time.monotonic()
                    raw = []
                    for sid in self.ids:
                        port.reset_input_buffer()
                        port.write(f'#{sid:03d}PRAD!'.encode('ascii'))
                        answer = port.read_until(b'!',128)
                        m = re.fullmatch(rf'#{sid:03d}P(\d{{4}})!', answer.decode('ascii',errors='replace').strip())
                        if not m:
                            raise RuntimeError(f'ID {sid} timed out or malformed reply: {answer!r}')
                        raw.append(int(m.group(1)))
                    graw = None
                    if self.gripper_id is not None:
                        port.reset_input_buffer()
                        port.write(f'#{self.gripper_id:03d}PRAD!'.encode('ascii'))
                        gans = port.read_until(b'!', 128)
                        gm = re.fullmatch(rf'#{self.gripper_id:03d}P(\d{{4}})!', gans.decode('ascii', errors='replace').strip())
                        if gm:
                            graw = int(gm.group(1))
                    end = time.monotonic()
                    if previous is not None:
                        for i,(v,p) in enumerate(zip(raw,previous)):
                            if abs(v-p)>self.jump:
                                raise RuntimeError(f'axis {i+1} single-frame jump {v-p:+d} exceeds {self.jump} raw')
                    previous = raw
                    recent.append(raw)
                    recent = recent[-5:]
                    filtered = median_frame(recent)
                    with self.lock:
                        self.data = (start,end,filtered)
                        if graw is not None:
                            self.gripper_raw = graw
                        self.history.append(raw)
                        self.history = self.history[-30:]
        except Exception as exc:
            with self.lock:
                self.error = str(exc)
        finally:
            self.opened.set()

    def get(self):
        with self.lock:
            return self.data, self.error, [row[:] for row in self.history]

    def get_gripper(self):
        with self.lock:
            return self.gripper_raw

    def close(self):
        self.quit.set()
        self.thread.join(timeout=1.0)


class Bridge(Node):
    def __init__(self, args, reader, ids, signs, scales):
        super().__init__('uarm_real_to_fake_bridge')
        self.args, self.reader = args, reader
        self.ns = '/uarm_follow_fake_174' if args.mode == 'fake' else '/uarm_follow_real'
        self.ids, self.signs, self.scales = ids, signs, scales
        self.q = None
        self.q_received = None
        self.controller_state = None
        self.shutdown_requested = threading.Event()
        self.targets_enabled = False
        self.first_sent = False
        self.tracking = False
        self.fault = None
        self.raw0 = self.q0 = None
        self.reference_not_before_ns = None
        self.last_ros_ns = 0
        self.last_log = time.monotonic()
        self.frames_published = 0
        self.pub = self.create_publisher(JointState, self.ns+'/uarm_follower/target', 1)
        self.stop_pub = self.create_publisher(Empty, self.ns+'/uarm_follower/stop', 1)
        self.create_subscription(JointState, self.ns+'/joint_states', self.on_state, 10)
        self.create_subscription(UInt8, self.ns+'/uarm_follower/state', self.on_controller_state, 10)
        ref_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, self.ns+'/uarm_follower/reference', self.on_reference, ref_qos)
        self.params = self.create_client(GetParameters, self.ns+'/controller_manager/get_parameters')
        self.controller_params = self.create_client(GetParameters, self.ns+'/uarm_follower/get_parameters')
        self.controllers = self.create_client(ListControllers, self.ns+'/controller_manager/list_controllers')
        self.interfaces = self.create_client(ListHardwareInterfaces, self.ns+'/controller_manager/list_hardware_interfaces')
        self.switch = self.create_client(SwitchController, self.ns+'/controller_manager/switch_controller')
        self.gripper_state = None
        self.last_gripper_t = 0.0
        self.grip_move_client = None
        self.grip_grasp_client = None
        if args.enable_gripper:
            from franka_msgs.action import Move as GripperMove, Grasp as GripperGrasp
            self._GripperMove, self._GripperGrasp = GripperMove, GripperGrasp
            self.grip_move_client = ActionClient(self, GripperMove, self.ns + '/franka_gripper/move')
            self.grip_grasp_client = ActionClient(self, GripperGrasp, self.ns + '/franka_gripper/grasp')
        self.timer = self.create_timer(1.0/args.rate, self.tick)

    def on_state(self, msg):
        if len(msg.name) != len(msg.position) or any(msg.name.count(n) != 1 for n in NAMES):
            self.fault = 'invalid joint_states names'; return
        by_name = dict(zip(msg.name,msg.position))
        q = [by_name[n] for n in NAMES]
        if not all(math.isfinite(v) for v in q):
            self.fault = 'nonfinite joint_states'; return
        self.q = q; self.q_received = time.monotonic()

    def on_controller_state(self,msg):
        self.controller_state = msg.data
        if msg.data == 1:
            self.tracking = True
        if msg.data in (2,3) and self.targets_enabled:
            self.fault = f'controller stopped (state {msg.data})'

    def on_reference(self, msg):
        stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        if self.reference_not_before_ns is None or stamp<self.reference_not_before_ns or self.q0 is not None:
            return
        if len(msg.name)!=7 or len(msg.position)!=7 or any(msg.name.count(n)!=1 for n in NAMES):
            self.fault='invalid controller activation reference'; return
        values=dict(zip(msg.name,msg.position)); q0=[values[n] for n in NAMES]
        if not all(math.isfinite(x) for x in q0) or self.q is None or time.monotonic()-self.q_received>.2:
            self.fault='reference or joint state invalid/stale'; return
        if max(abs(a-b) for a,b in zip(q0,self.q))>.01:
            self.fault='current joint state differs from activation reference'; return
        self.q0=q0
        print('控制器激活时锁存的参考姿态:',q0,flush=True)
        print('首个目标相对控制器参考误差 rad:',[q0[i]-q0[i] for i in range(7)],flush=True)
        self.targets_enabled=True

    def wait(self, pred, timeout, description):
        end = time.monotonic()+timeout
        while time.monotonic()<end and not pred():
            rclpy.spin_once(self,timeout_sec=.01)
            if self.shutdown_requested.is_set(): raise RuntimeError('operator stopped')
            if self.fault: raise RuntimeError(self.fault)
        if not pred(): raise RuntimeError(f'timed out waiting for {description}')

    def call(self, client, req, description):
        if not client.wait_for_service(timeout_sec=5):
            raise RuntimeError(f'{description} service unavailable')
        future=client.call_async(req)
        self.wait(future.done,5,description)
        if future.exception(): raise RuntimeError(f'{description}: {future.exception()}')
        return future.result()

    def setup_hardware(self):
        req=GetParameters.Request(); req.names=['robot_description']
        result=self.call(self.params,req,'robot description')
        xml=result.values[0].string_value
        plugins=[e.text for e in ET.fromstring(xml).findall('.//ros2_control/hardware/plugin')]
        expected='fake_components/GenericSystem' if self.args.mode=='fake' else 'franka_hardware/FrankaHardwareInterface'
        if plugins != [expected]:
            raise RuntimeError(f'hardware plugin does not match selected mode: {plugins}')
        if self.args.mode=='real':
            ips=[e.text for e in ET.fromstring(xml).findall(".//ros2_control/hardware/param[@name='robot_ip']")]
            if ips != [self.args.robot_ip]: raise RuntimeError(f'robot IP mismatch: {ips}')
        ctrls=self.call(self.controllers,ListControllers.Request(),'controllers')
        table={c.name:c.state for c in ctrls.controller}
        if table.get('uarm_follower') != 'inactive' or table.get('joint_state_broadcaster') != 'active':
            raise RuntimeError(f'expected inactive follower and active broadcaster: {table}')
        if any(c.state=='active' and c.name!='joint_state_broadcaster' for c in ctrls.controller):
            raise RuntimeError(f'another controller is active: {table}')
        interfaces=self.call(self.interfaces,ListHardwareInterfaces.Request(),'hardware interfaces')
        commands={i.name:i for i in interfaces.command_interfaces}
        for name in NAMES:
            ci=commands.get(name+'/effort')
            if ci is None or not ci.is_available or ci.is_claimed:
                raise RuntimeError(f'effort command interface unavailable/claimed: {name}')
        preq=GetParameters.Request(); preq.names=['allow_real_hardware','max_relative_rad','allowed_joints']
        values=self.call(self.controller_params,preq,'follower parameters').values
        if self.args.mode=='real' and not values[0].bool_value:
            raise RuntimeError('real hardware not allowed by controller')
        allowed=set(values[2].integer_array_value)
        if not self.args.active_joints.issubset(allowed): raise RuntimeError(f'active axes not allowed by controller: {allowed}')
        if self.args.max_relative>values[1].double_value+1e-12:
            raise RuntimeError(f'bridge relative limit exceeds controller: {values[1].double_value}')
        self.wait(lambda:self.q is not None and self.pub.get_subscription_count()>0 and self.stop_pub.get_subscription_count()>0,5,'state and subscriptions')
        print(f'确认 {expected}，力矩接口空闲。',flush=True)

    def establish_reference(self):
        self.wait(lambda:len(self.reader.get()[2])>=12,5,'12 U-Arm samples')
        data,error,history=self.reader.get()
        if error: raise RuntimeError(error)
        samples=history[-12:]
        peak=[max(row[i] for row in samples)-min(row[i] for row in samples) for i in range(7)]
        if max(peak)>self.args.still_threshold:
            raise RuntimeError(f'U-Arm not stationary, 12-frame peaks {peak}; hold still and restart')
        if time.monotonic()-data[0]>self.args.max_sample_age:
            raise RuntimeError('serial input stale during startup')
        if self.q is None or time.monotonic()-self.q_received>.2:
            raise RuntimeError('joint_states stale during startup')
        self.raw0=[statistics.median(row[i] for row in samples) for i in range(7)]
        before=self.q[:]
        initial=relative_target(self.raw0,self.raw0,before,self.signs,self.scales,self.args.active_joints,self.args.deadband_rad,self.args.max_relative)
        error=[initial[i]-self.q[i] for i in range(7)]
        if any(e != 0.0 for e in error): raise RuntimeError(f'initial mismatch: {error}')
        if any(not LO[i]+.20<=initial[i]<=HI[i]-.20 for i in range(7)):
            raise RuntimeError('initial joints outside controller margin')
        print('主臂参考原始值:',self.raw0, '静止峰峰值:',peak,flush=True)
        print('FR3 激活前当前角:',before,flush=True)
        print('初始目标误差 rad:',error,'（逐轴精确为 0）',flush=True)

    def activate(self):
        req=SwitchController.Request()
        req.activate_controllers=['uarm_follower']; req.strictness=SwitchController.Request.STRICT
        req.activate_asap=True; req.timeout.sec=3
        self.reference_not_before_ns=self.get_clock().now().nanoseconds
        response=self.call(self.switch,req,'activate follower')
        if not response.ok: raise RuntimeError('follower activation refused')
        self.wait(lambda:self.tracking,3,'controller tracking')
        print(f'{self.args.mode} 控制器已激活；按 q 或 Ctrl+C 停止。有效轴:',sorted(self.args.active_joints),flush=True)

    def tick(self):
        if not self.targets_enabled or self.shutdown_requested.is_set() or self.fault:
            return
        data,error,_=self.reader.get()
        if error: self.fault='serial: '+error; return
        if not data or time.monotonic()-data[0]>self.args.max_sample_age:
            self.fault='serial sample stale'; return
        if self.q_received is None or time.monotonic()-self.q_received>.30:
            self.fault='joint state stale'; return
        ros_now=self.get_clock().now()
        if ros_now.nanoseconds<=self.last_ros_ns:
            self.fault='ROS clock did not advance'; return
        self.last_ros_ns=ros_now.nanoseconds
        # Hold q0 for all messages until controller acknowledges tracking.
        target = relative_target(data[2],self.raw0,self.q0,self.signs,self.scales,self.args.active_joints,self.args.deadband_rad,self.args.max_relative) if self.tracking else self.q0[:]
        if not self.first_sent:
            if target != self.q0 or self.q is None or max(abs(a-b) for a,b in zip(self.q,self.q0))>.01:
                self.fault='initial target differs from activation reference or live state changed'; return
            print('首条目标相对锁存参考误差:',[target[i]-self.q0[i] for i in range(7)],flush=True)
            self.first_sent=True
        if any(not math.isfinite(q) or q<LO[i]+.20 or q>HI[i]-.20 for i,q in enumerate(target)):
            self.fault='target outside controller range'; return
        msg=JointState(); msg.header.stamp=ros_now.to_msg(); msg.name=NAMES; msg.position=target
        self.pub.publish(msg); self.frames_published+=1
        if self.args.enable_gripper:
            self._update_gripper()
        now=time.monotonic()
        if now-self.last_log>=1:
            print('目标增量 rad:',[round(target[i]-self.q0[i],4) for i in range(7)],
                  '当前关节:',[round(q,4) for q in self.q],
                  '串口数据年龄 ms:',round((now-data[0])*1000,1),flush=True)
            self.last_log=now

    def _update_gripper(self):
        graw = self.reader.get_gripper()
        if graw is None:
            return
        now = time.monotonic()
        if now - self.last_gripper_t < 0.4:
            return
        o, c = self.args.gripper_open_raw, self.args.gripper_close_raw
        ratio = (graw - o) / (c - o)
        if ratio >= 0.65 and self.gripper_state != 'closed':
            if self.grip_grasp_client.server_is_ready():
                goal = self._GripperGrasp.Goal()
                goal.width = 0.0
                goal.speed = 0.1
                goal.force = float(self.args.gripper_force)
                goal.epsilon.inner = 0.08
                goal.epsilon.outer = 0.08
                self.grip_grasp_client.send_goal_async(goal)
                self.gripper_state = 'closed'
                self.last_gripper_t = now
                print(f'[夹爪] 闭合抓取 (raw={graw}, force={goal.force}N)', flush=True)
        elif ratio <= 0.35 and self.gripper_state != 'open':
            if self.grip_move_client.server_is_ready():
                goal = self._GripperMove.Goal()
                goal.width = 0.08
                goal.speed = 0.15
                self.grip_move_client.send_goal_async(goal)
                self.gripper_state = 'open'
                self.last_gripper_t = now
                print(f'[夹爪] 张开 (raw={graw})', flush=True)

    def stop_controller(self):
        self.targets_enabled=False
        if self.stop_pub.get_subscription_count() == 0:
            print('停止消息无订阅者；无法确认控制器收到停止。',file=sys.stderr,flush=True); return False
        self.stop_pub.publish(Empty())
        self.stop_pub.wait_for_all_acked(Duration(seconds=.3))
        end=time.monotonic()+3.0
        while time.monotonic()<end and self.controller_state != 3:
            rclpy.spin_once(self,timeout_sec=.02)
        if self.controller_state == 3:
            print('已发送显式停止，控制器已确认停止并保持（状态 3）。',flush=True)
            return True
        print(f'已发送停止，但未确认完全停住；控制器状态={self.controller_state}。',file=sys.stderr,flush=True)
        return False


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--config',default=str(ROOT/'uarm_config.yaml'))
    ap.add_argument('--mode',choices=['fake','real'],default='fake')
    ap.add_argument('--robot-ip',default='192.168.3.1')
    ap.add_argument('--active-joints',type=parse_active,default=parse_active('1'))
    ap.add_argument('--rate',type=float,default=50.0)
    ap.add_argument('--jump-threshold',type=int,default=80)
    ap.add_argument('--still-threshold',type=int,default=35)
    ap.add_argument('--max-sample-age',type=float,default=.12)
    ap.add_argument('--deadband-rad',type=float,default=.01)
    ap.add_argument('--max-relative',type=float,default=.35)
    ap.add_argument('--enable-gripper',action='store_true')
    ap.add_argument('--gripper-open-raw',type=float,default=None)
    ap.add_argument('--gripper-close-raw',type=float,default=None)
    ap.add_argument('--gripper-force',type=float,default=20.0)
    args=ap.parse_args()
    expected_domain='174' if args.mode=='fake' else '175'
    if os.environ.get('ROS_DOMAIN_ID')!=expected_domain or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        ap.error(f'{args.mode} mode requires ROS_DOMAIN_ID={expected_domain} and ROS_LOCALHOST_ONLY=1')
    if args.enable_gripper and (args.gripper_open_raw is None or args.gripper_close_raw is None or abs(args.gripper_close_raw - args.gripper_open_raw) < 20):
        ap.error('--enable-gripper requires --gripper-open-raw and --gripper-close-raw differing by at least 20')
    if not 10<=args.rate<=100 or not 1<=args.jump_threshold<=500 or not 1<=args.still_threshold<=args.jump_threshold or not .06<=args.max_sample_age<=.25 or not 0<=args.deadband_rad<=.1 or not .21<=args.max_relative<=3.5:
        ap.error('invalid rate/jump/stillness/age limits')
    port,baud,ids,signs,scales=load_settings(args.config)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    reader=SerialReader(port,baud,ids,args.jump_threshold,gripper_id=(7 if args.enable_gripper else None))
    bridge=Bridge(args,reader,ids,signs,scales)
    old_sigint=signal.getsignal(signal.SIGINT)
    signal.signal(signal.SIGINT,lambda signum,frame: bridge.shutdown_requested.set())
    terminal_settings=None
    if sys.stdin.isatty():
        terminal_settings=termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
    activated=False
    try:
        print(f'串口 {port}；只读 PRAD，发布 {args.rate:g} Hz；请保持 U-Arm 静止。',flush=True)
        reader.start()
        bridge.setup_hardware()
        bridge.establish_reference()
        activated=True  # From here activation may occur even if a service call fails.
        bridge.activate()
        while not bridge.shutdown_requested.is_set() and not bridge.fault:
            rclpy.spin_once(bridge,timeout_sec=.01)
            if sys.stdin.isatty() and select.select([sys.stdin],[],[],0)[0]:
                if sys.stdin.read(1).lower()=='q': bridge.shutdown_requested.set()
        if bridge.fault:
            print('桥接故障:',bridge.fault,file=sys.stderr,flush=True)
            return 1
        return 0
    except Exception as exc:
        print('桥接终止:',exc,file=sys.stderr,flush=True)
        traceback.print_exc()
        return 1
    finally:
        if activated:
            bridge.stop_controller()
        reader.close()
        if terminal_settings is not None:
            termios.tcsetattr(sys.stdin,termios.TCSADRAIN,terminal_settings)
        signal.signal(signal.SIGINT,old_sigint)
        bridge.destroy_node()
        rclpy.try_shutdown()
        print(f'桥接已退出，发布 {bridge.frames_published} 帧。',flush=True)

if __name__=='__main__':
    sys.exit(main())
