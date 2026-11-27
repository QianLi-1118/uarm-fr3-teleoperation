#!/usr/bin/python3
"""Read-only, arrival-time aligned FR3 + dual-D405 episode recorder."""
import argparse
import json
import math
import os
import fcntl
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
import uuid
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

import cv2
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import pyrealsense2 as rs
import yaml
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

ROOT = Path(__file__).resolve().parent
TOPICS = {
    'joint_state': '/uarm_follow_real/joint_states',
    'target': '/uarm_follow_real/uarm_follower/target',
    'gripper': '/uarm_follow_real/franka_gripper/joint_states',
}
NAMES = [f'fr3_joint{i}' for i in range(1, 8)]
FINGERS = ['fr3_finger_joint1', 'fr3_finger_joint2']
SOURCES = ('wrist_view', 'exterior_view', 'joint_state', 'target', 'gripper')
AGE_LIMIT_NS = {'wrist_view': 100_000_000, 'exterior_view': 100_000_000,
                'joint_state': 50_000_000, 'target': 50_000_000, 'gripper': 150_000_000}
WINDOW = 'FR3 D405 Recorder | SPACE REC/STOP | S SAVE | D DISCARD | Q QUIT'
CAMERA_START_LOCK = threading.Lock()


def load_cameras(path):
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    cameras = cfg['cameras']
    serials = {'wrist_view': str(cameras['wrist']['serial']),
               'exterior_view': str(cameras['global']['serial'])}
    if len(set(serials.values())) != 2 or any(not s for s in serials.values()):
        raise ValueError('camera config must contain two distinct nonempty serial numbers')
    color = cfg['color']
    if (color['width'], color['height'], color['fps'], str(color['format']).lower()) != (640,480,30,'bgr8'):
        raise ValueError('camera_config.yaml must request 640x480 @ 30fps bgr8')
    return serials


def ordered_positions(msg, expected):
    if len(msg.name) != len(msg.position):
        raise ValueError('joint names/positions length mismatch')
    if any(msg.name.count(n) != 1 for n in expected):
        raise ValueError('missing or duplicated expected joint names')
    positions = dict(zip(msg.name, msg.position))
    values = tuple(float(positions[n]) for n in expected)
    if not all(math.isfinite(v) for v in values):
        raise ValueError('nonfinite joint value')
    return values


class Latest:
    def __init__(self):
        self.lock = threading.Lock()
        self.data = {k: None for k in SOURCES}
        self.errors = {k: 'waiting for data' for k in SOURCES}
    def update(self, source, ts_ns, value):
        with self.lock:
            self.data[source] = (ts_ns, value)
            self.errors[source] = None
    def error(self, source, error):
        with self.lock:
            self.data[source] = None
            self.errors[source] = str(error)
    def snapshot(self):
        with self.lock:
            copy = dict(self.data)
            errors = dict(self.errors)
            # All sampled arrivals are <= this shared cutoff.
            now = time.monotonic_ns()
        return now, copy, errors


def assess(now, data, errors):
    ages = {}
    reasons = []
    times = []
    for source in SOURCES:
        item = data[source]
        if item is None:
            ages[source] = None
            reasons.append(f'{source}: {errors[source] or "missing"}')
            continue
        age = now-item[0]
        ages[source] = age/1e6
        times.append(item[0])
        if age < 0 or age > AGE_LIMIT_NS[source]:
            reasons.append(f'{source}: age={age/1e6:.1f}ms')
    skew = (max(times)-min(times))/1e6 if len(times)==len(SOURCES) else None
    return ages, skew, reasons


class CameraReader(threading.Thread):
    def __init__(self, source, serial, latest, quit_event):
        super().__init__(name=source, daemon=True)
        self.source, self.serial, self.latest, self.quit_event = source, serial, latest, quit_event
        self.frames = 0
        self.missing = 0
        self.last_number = None
        self.restarts = 0
    def run(self):
        while not self.quit_event.is_set():
            pipeline=rs.pipeline(); started=False
            try:
                cfg=rs.config(); cfg.enable_device(self.serial)
                cfg.enable_stream(rs.stream.color,640,480,rs.format.bgr8,30)
                with CAMERA_START_LOCK:
                    profile=pipeline.start(cfg); started=True
                video=profile.get_stream(rs.stream.color).as_video_stream_profile()
                if (video.width(),video.height(),video.fps(),video.format()) != (640,480,30,rs.format.bgr8):
                    raise RuntimeError('unexpected negotiated color stream profile')
                self.last_number = None
                while not self.quit_event.is_set():
                    # UI independently monitors 100 ms freshness while this call waits.
                    frames=pipeline.wait_for_frames(1500)
                    arrival=time.monotonic_ns()  # Immediately after the frame is delivered.
                    color=frames.get_color_frame()
                    if not color:
                        raise RuntimeError('color frame missing')
                    number=color.get_frame_number()
                    if self.last_number is not None and number > self.last_number+1:
                        self.missing += number-self.last_number-1
                    self.last_number=number
                    image=np.asanyarray(color.get_data()).copy()
                    if image.shape != (480,640,3) or image.dtype != np.uint8:
                        raise RuntimeError('unexpected BGR image shape/type')
                    self.frames+=1
                    self.latest.update(self.source,arrival,image)
            except Exception as exc:
                if not self.quit_event.is_set():
                    self.restarts+=1
                    self.latest.error(self.source, exc)
                    print(f'\033[31mCAMERA {self.source} {self.serial}: {exc}\033[0m',flush=True)
                    self.quit_event.wait(1.0)
            finally:
                if started:
                    try: pipeline.stop()
                    except Exception: pass


class TopicReader(Node):
    def __init__(self, latest):
        super().__init__('fr3_d405_episode_recorder')
        self.latest=latest
        # BEST_EFFORT request accepts both BEST_EFFORT and RELIABLE publishers.
        qos=QoSProfile(depth=5,reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE)
        self.subscriptions_kept=[]
        for source,topic in TOPICS.items():
            self.subscriptions_kept.append(self.create_subscription(
                JointState,topic,lambda msg,s=source:self.callback(s,msg),qos))
    def callback(self, source, msg):
        arrival=time.monotonic_ns()  # Never use ROS header timestamps for alignment.
        try:
            values=ordered_positions(msg,FINGERS if source=='gripper' else NAMES)
            if source=='gripper':
                if any(v<0 for v in values): raise ValueError('negative finger position')
                values=float(sum(values))
            self.latest.update(source,arrival,values)
        except Exception as exc:
            self.latest.error(source,exc)


@dataclass
class Frame:
    sample_ns: int
    arrival_ns: list
    ages_ms: list
    skew_ms: object
    reasons: list
    joint: object
    target: object
    gripper: object
    wrist: object = None
    exterior: object = None


class Episode:
    """Hold references to immutable camera snapshots; no encoding while recording."""
    def __init__(self, task, fps):
        self.task=task; self.fps=fps; self.frames=[]
        self.started_wall=datetime.now(timezone.utc).isoformat()
        self.started_monotonic_ns=time.monotonic_ns()
        self.recording_id=uuid.uuid4().hex
        self.deadline_misses=0
        self.extra_errors=[]
        self.closed=False
        self.raw_bytes=0
    def append(self,now,data,ages,skew,reasons):
        wrist=data['wrist_view'][1] if data['wrist_view'] else None
        exterior=data['exterior_view'][1] if data['exterior_view'] else None
        frame=Frame(now,[data[s][0] if data[s] is not None else -1 for s in SOURCES],
            [ages[s] if ages[s] is not None else float('nan') for s in SOURCES],
            skew,list(reasons),data['joint_state'][1] if data['joint_state'] else None,
            data['target'][1] if data['target'] else None,
            data['gripper'][1] if data['gripper'] else None,wrist,exterior)
        self.frames.append(frame)
        self.raw_bytes+=sum(img.nbytes for img in (wrist,exterior) if img is not None)
        return True
    def memory_bytes(self):
        # Conservative: repeated frames are counted again, and Python overhead is extra.
        return self.raw_bytes
    def finish(self): self.closed=True
    def ready(self): return self.closed
    def problems(self):
        result=list(self.extra_errors)
        if self.deadline_misses:result.append(f'{self.deadline_misses} missed sampling deadlines')
        if len(self.frames)<2:result.append('at least two samples required for next-frame gripper action')
        bad=sum(bool(f.reasons) for f in self.frames)
        if bad:result.append(f'{bad} samples with stale or missing sources')
        if any(f.wrist is None or f.exterior is None or f.joint is None or
               f.target is None or f.gripper is None for f in self.frames):
            result.append('missing image or robot data')
        return result


MODALITY={
    'state':{'single_arm':{'start':0,'end':7},'gripper':{'start':7,'end':8}},
    'action':{'single_arm':{'start':0,'end':7},'gripper':{'start':7,'end':8}},
    'video':{'wrist_view':{'original_key':'observation.images.wrist_view'},
             'exterior_view':{'original_key':'observation.images.exterior_view'}},
    'annotation':{'human.task_description':{}},
}


def _json_bytes(value):
    return (json.dumps(value,ensure_ascii=False,indent=2,allow_nan=False)+'\n').encode('utf-8')


def _atomic_write(path,content):
    path.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(prefix='.atomic_',dir=path.parent)
    try:
        with os.fdopen(fd,'wb') as f:
            f.write(content); f.flush(); os.fsync(f.fileno())
        os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)


def _read_jsonl(path):
    with path.open(encoding='utf-8') as f:
        return [json.loads(line) for line in f if line.strip()]


def _jsonl_bytes(rows):
    return ''.join(json.dumps(row,ensure_ascii=False,allow_nan=False)+'\n' for row in rows).encode('utf-8')


def _info(fps,episodes,tasks):
    names=NAMES+['gripper_width']
    features={key:{'dtype':'float32','shape':[8],'names':names} for key in ('observation.state','action')}
    for key,dtype in [('timestamp','float32'),('annotation.human.task_description','int64'),
                      ('task_index','int64'),('episode_index','int64'),('index','int64'),
                      ('next.reward','float32'),('next.done','bool')]:
        features[key]={'dtype':dtype,'shape':[1],'names':None}
    for view in ('wrist_view','exterior_view'):
        features['observation.images.'+view]={'dtype':'video','shape':[480,640,3],
            'names':['height','width','channels'],
            'info':{'video.height':480,'video.width':640,'video.codec':'h264',
                    'video.pix_fmt':'yuv420p','video.is_depth_map':False,
                    'video.fps':fps,'video.channels':3,'has_audio':False}}
    return {'codebase_version':'v2.0','robot_type':'fr3',
        'total_episodes':len(episodes),'total_frames':sum(e['length'] for e in episodes),
        'total_tasks':len(tasks),'total_videos':2*len(episodes),
        'total_chunks':(len(episodes)+999)//1000,'chunks_size':1000,'fps':fps,
        'splits':{'train':f'0:{len(episodes)}'},
        'data_path':'data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet',
        'video_path':'videos/chunk-{episode_chunk:03d}/{video_key}/episode_{episode_index:06d}.mp4',
        'features':features}


def _recover(root):
    journal=root/'.pending_episode.json'
    if not journal.exists():return
    tx=json.loads(journal.read_text(encoding='utf-8'))
    # Roll forward an interrupted commit. Never overwrite a pre-existing data file.
    for source,dest in tx['moves']:
        src=root/source; dst=root/dest
        if src.exists():
            if dst.exists():raise RuntimeError(f'commit collision: {dst}')
            dst.parent.mkdir(parents=True,exist_ok=True); os.replace(src,dst)
        elif not dst.exists():raise RuntimeError(f'incomplete dataset transaction: missing {dst}')
    for name,content in tx['metadata'].items():
        _atomic_write(root/'meta'/name,content.encode('utf-8'))
    journal.unlink()
    shutil.rmtree(root/tx['stage'],ignore_errors=True)


def _dataset_state(root,fps):
    meta=root/'meta'
    files=[meta/name for name in ('info.json','episodes.jsonl','tasks.jsonl','modality.json')]
    exists=[p.exists() for p in files]
    if not any(exists):
        if any((root/d).exists() and any((root/d).rglob('*.*')) for d in ('data','videos')):
            raise RuntimeError('dataset has data but no metadata; refusing to overwrite')
        return [],[]
    if not all(exists):raise RuntimeError('incomplete dataset metadata; refusing to append')
    info=json.loads(files[0].read_text(encoding='utf-8'))
    episodes=_read_jsonl(files[1]); tasks=_read_jsonl(files[2])
    modality=json.loads(files[3].read_text(encoding='utf-8'))
    if modality!=MODALITY or info.get('codebase_version')!='v2.0' or float(info.get('fps',0))!=fps:
        raise RuntimeError('existing dataset modality/version/fps incompatible')
    if [e['episode_index'] for e in episodes]!=list(range(len(episodes))):
        raise RuntimeError('existing episode numbering is not contiguous')
    if [t['task_index'] for t in tasks]!=list(range(len(tasks))) or len({t['task'] for t in tasks})!=len(tasks):
        raise RuntimeError('existing task indexes/descriptions invalid')
    if any(not isinstance(e.get('length'),int) or e['length']<=0 for e in episodes):
        raise RuntimeError('invalid existing episode length')
    if any(info.get(k)!=v for k,v in [('total_episodes',len(episodes)),('total_frames',sum(e['length'] for e in episodes)),('total_tasks',len(tasks)),('total_videos',2*len(episodes))]):
        raise RuntimeError('existing dataset metadata totals disagree')
    for i in range(len(episodes)):
        chunk=i//1000; name=f'episode_{i:06d}'
        paths=[root/f'data/chunk-{chunk:03d}/{name}.parquet']
        paths += [root/f'videos/chunk-{chunk:03d}/observation.images.{v}/{name}.mp4' for v in ('wrist_view','exterior_view')]
        if any(not p.is_file() for p in paths):raise RuntimeError(f'episode {i} missing data/video')
    return episodes,tasks


def check_dataset(root,fps):
    root=Path(root)
    if not root.exists():return [],[]
    with (root/'.writer.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        _recover(root)
        return _dataset_state(root,fps)


def _encode_video(frames,attr,path,fps):
    cmd=['ffmpeg','-nostdin','-hide_banner','-loglevel','error','-y',
         '-f','rawvideo','-pixel_format','bgr24','-video_size','640x480',
         '-framerate',str(fps),'-i','pipe:0','-an','-c:v','libx264',
         '-pix_fmt','yuv420p','-crf','20','-movflags','+faststart',str(path)]
    with tempfile.TemporaryFile() as errors:
        proc=subprocess.Popen(cmd,stdin=subprocess.PIPE,stderr=errors)
        try:
            for frame in frames:
                image=getattr(frame,attr)
                if image.shape!=(480,640,3) or image.dtype!=np.uint8 or not image.flags.c_contiguous:
                    raise RuntimeError('invalid BGR frame')
                proc.stdin.write(memoryview(image).cast('B'))
            proc.stdin.close(); status=proc.wait()
            if status:raise RuntimeError(f'ffmpeg exited with status {status}')
        except BaseException as exc:
            if proc.stdin and not proc.stdin.closed:
                try:proc.stdin.close()
                except BrokenPipeError:pass
            if proc.poll() is None:proc.terminate()
            proc.wait(); errors.seek(0)
            details=errors.read().decode('utf-8','replace')[-2000:]
            raise RuntimeError(f'video encoding failed: {exc} {details}') from exc


def save_episode(ep, serials, root):
    if not ep.ready():raise RuntimeError('stop recording before saving')
    problems=ep.problems()
    if problems:raise RuntimeError('invalid episode, save refused: '+'; '.join(problems))
    root=Path(root);root.mkdir(parents=True,exist_ok=True)
    with (root/'.writer.lock').open('a+') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        _recover(root)
        episodes,tasks=_dataset_state(root,ep.fps)
        # If an earlier save was interrupted during commit, recovery may have
        # completed this same in-memory recording. Do not append it twice.
        for previous in episodes:
            if previous.get('recording_id')==ep.recording_id:
                number=previous['episode_index']; chunk=number//1000
                return root/f'data/chunk-{chunk:03d}/episode_{number:06d}.parquet',{
                    'num_frames':previous['length'],'episode_index':number,
                    'max_skew_ms':previous.get('max_skew_ms')}
        number=len(episodes); chunk=number//1000; first=sum(e['length'] for e in episodes)
        task=ep.task.strip()
        task_idx=next((t['task_index'] for t in tasks if t['task']==task),None)
        if task_idx is None:
            task_idx=len(tasks);tasks.append({'task_index':task_idx,'task':task})
        usable=ep.frames[:-1]; count=len(usable); basename=f'episode_{number:06d}'
        stage=Path(tempfile.mkdtemp(prefix='.episode_tmp_',dir=root)); journal=root/'.pending_episode.json'
        try:
            obs=np.asarray([list(f.joint)+[f.gripper] for f in usable],dtype=np.float32)
            action=np.asarray([list(f.target)+[ep.frames[i+1].gripper] for i,f in enumerate(usable)],dtype=np.float32)
            if obs.shape!=(count,8) or action.shape!=(count,8) or not np.isfinite(obs).all() or not np.isfinite(action).all():
                raise RuntimeError('invalid/non-finite observation or action')
            columns={
                'observation.state':pa.array(obs.tolist(),type=pa.list_(pa.float32(),8)),
                'action':pa.array(action.tolist(),type=pa.list_(pa.float32(),8)),
                'timestamp':pa.array(np.arange(count,dtype=np.float32)/ep.fps,type=pa.float32()),
                'annotation.human.task_description':pa.array([task_idx]*count,type=pa.int64()),
                'task_index':pa.array([task_idx]*count,type=pa.int64()),
                'episode_index':pa.array([number]*count,type=pa.int64()),
                'index':pa.array(range(first,first+count),type=pa.int64()),
                'next.reward':pa.array(np.zeros(count,dtype=np.float32),type=pa.float32()),
                'next.done':pa.array([False]*(count-1)+[True],type=pa.bool_()),
            }
            pq.write_table(pa.table(columns),stage/(basename+'.parquet'))
            print(f'编码并保存 episode {number}: {count} 帧，可能需要一些时间...',flush=True)
            for view,attr in [('wrist_view','wrist'),('exterior_view','exterior')]:
                _encode_video(usable,attr,stage/(view+'.mp4'),ep.fps)
            skews=[f.skew_ms for f in ep.frames if f.skew_ms is not None]
            episodes.append({'episode_index':number,'tasks':[task],'length':count,'recording_id':ep.recording_id,
                'max_skew_ms':max(skews) if skews else None,'anomaly_frame_count':0,
                'camera_serials':serials,'timestamp_clock':'host monotonic arrival',
                'gripper_action':'next measured width; proxy, not a gripper command'})
            meta={'modality.json':_json_bytes(MODALITY).decode(),
                  'info.json':_json_bytes(_info(ep.fps,episodes,tasks)).decode(),
                  'episodes.jsonl':_jsonl_bytes(episodes).decode(),
                  'tasks.jsonl':_jsonl_bytes(tasks).decode()}
            moves=[(str((stage/(basename+'.parquet')).relative_to(root)),f'data/chunk-{chunk:03d}/{basename}.parquet')]
            for view in ('wrist_view','exterior_view'):
                moves.append((str((stage/(view+'.mp4')).relative_to(root)),f'videos/chunk-{chunk:03d}/observation.images.{view}/{basename}.mp4'))
            for _,dest in moves:
                if (root/dest).exists():raise RuntimeError(f'episode destination already exists: {dest}')
            _atomic_write(journal,_json_bytes({'stage':stage.name,'moves':moves,'metadata':meta}))
            _recover(root)
            return root/f'data/chunk-{chunk:03d}/{basename}.parquet',{'num_frames':count,'episode_index':number,'max_skew_ms':episodes[-1]['max_skew_ms']}
        finally:
            # A journal means the next launch must complete the transaction.
            if not journal.exists():shutil.rmtree(stage,ignore_errors=True)


def panel(image, source, serial, mode, count, online):
    img=np.zeros((480,640,3),np.uint8) if image is None else image.copy()
    if image is None:cv2.putText(img,'CAMERA OFFLINE',(155,240),cv2.FONT_HERSHEY_SIMPLEX,.9,(0,0,255),2)
    cv2.rectangle(img,(0,0),(639,65),(0,0,0),-1)
    text=f'{source} {serial} | {mode} | frames {count}'
    cv2.putText(img,text,(8,23),cv2.FONT_HERSHEY_SIMPLEX,.53,(0,255,0) if online else (0,0,255),1,cv2.LINE_AA)
    return img


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--task',required=True,help='English task description saved in meta.json')
    ap.add_argument('--fps',type=float,default=20.0)
    ap.add_argument('--config',default=str(ROOT/'camera_config.yaml'))
    ap.add_argument('--output',default=str(ROOT/'fr3_gr00t_lerobot_v2'))
    ap.add_argument('--max-memory-mb',type=int,default=2048,help='raw image buffer limit in MiB')
    ap.add_argument('--self-test',action='store_true',help='Preview real cameras and exit without recording')
    ap.add_argument('--self-test-seconds',type=float,default=10)
    args=ap.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='175' or os.environ.get('ROS_LOCALHOST_ONLY')!='1':
        ap.error('requires ROS_DOMAIN_ID=175 and ROS_LOCALHOST_ONLY=1')
    if not math.isfinite(args.fps) or not 1<=args.fps<=30 or not args.fps.is_integer() or not 32<=args.max_memory_mb<=8192 or args.self_test_seconds<=0:
        ap.error('invalid fps, memory, or self-test duration')
    if not args.task.strip(): ap.error('--task must not be empty')
    if not args.self_test:
        episodes,tasks=check_dataset(args.output,args.fps)
        print(f'数据集续采: {len(episodes)} 条，{sum(e["length"] for e in episodes)} 帧，{len(tasks)} 项任务',flush=True)
    serials=load_cameras(args.config)
    available={d.get_info(rs.camera_info.serial_number):d for d in rs.context().query_devices()}
    for name,serial in serials.items():
        if serial not in available: raise RuntimeError(f'{name} camera {serial} is not connected')
        if 'D405' not in available[serial].get_info(rs.camera_info.name):raise RuntimeError(f'{serial} is not D405')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    latest=Latest(); shutdown=threading.Event()
    node=TopicReader(latest); executor=SingleThreadedExecutor(); executor.add_node(node)
    spin_thread=threading.Thread(target=executor.spin,name='ros_subscriptions',daemon=True); spin_thread.start()
    cameras=[CameraReader(name,serial,latest,shutdown) for name,serial in serials.items()]
    for camera in cameras:camera.start()
    previous_int=signal.getsignal(signal.SIGINT)
    signal.signal(signal.SIGINT,lambda *_:shutdown.set())
    state='IDLE'; ep=None; next_sample=None; alert_signature=None; notice='Waiting for all five sources'; notice_until=0
    quit_armed_until=0; started=time.monotonic()
    period_ns=round(1e9/args.fps)
    try:
        cv2.namedWindow(WINDOW,cv2.WINDOW_NORMAL)
        cv2.resizeWindow(WINDOW,1280,550)
        print('录制器已启动（只订阅；不控制 FR3/U-Arm）。SPACE 开始/停止，s 保存，d 丢弃，q 退出。',flush=True)
        while not shutdown.is_set():
            now,data,errors=latest.snapshot(); ages,skew,reasons=assess(now,data,errors)
            signature=tuple(r.split(':')[0] for r in reasons)
            if state=='REC' and reasons and not any(e.startswith('source anomaly:') for e in ep.extra_errors):
                ep.extra_errors.append('source anomaly: '+'; '.join(reasons))
            if signature!=alert_signature:
                if reasons:print('\033[31m数据源异常: '+'; '.join(reasons)+'\033[0m',flush=True)
                elif alert_signature:print('\033[32m所有数据源在线且帧龄符合要求\033[0m',flush=True)
                alert_signature=signature
            if state=='REC' and now>=next_sample:
                missed=max(0,(now-next_sample)//period_ns)
                if missed:
                    ep.deadline_misses+=int(missed)
                    print(f'\033[31m采样调度超时，跳过 {missed} 个时刻\033[0m',flush=True)
                next_sample+=(missed+1)*period_ns
                if ep.memory_bytes()+2*640*480*3>args.max_memory_mb*1024*1024:
                    ep.finish(); state='PENDING'; notice='Memory limit reached; stopped recording';notice_until=time.monotonic()+5
                    print('已到原始画面内存上限，录制停止；请保存或丢弃。',flush=True)
                else:
                    ep.append(now,data,ages,skew,reasons)
            count=len(ep.frames) if ep else 0
            images=[]
            for source,label in (('wrist_view','WRIST'),('exterior_view','EXTERIOR')):
                item=data[source]; online=item is not None and ages[source] is not None and ages[source]<=100
                images.append(panel(item[1] if item else None,label,serials[source],state,count,online))
            combined=np.hstack(images)
            robot_ok=all(ages[s] is not None and 0<=ages[s]<=50 for s in ('joint_state','target'))
            grip_ok=ages['gripper'] is not None and 0<=ages['gripper']<=AGE_LIMIT_NS['gripper']/1e6
            cv2.putText(combined,f'FR3+TARGET: {"ONLINE" if robot_ok else "OFFLINE/STALE"}',(8,48),cv2.FONT_HERSHEY_SIMPLEX,.48,(0,255,0) if robot_ok else (0,0,255),1,cv2.LINE_AA)
            cv2.putText(combined,f'GRIPPER: {"ONLINE" if grip_ok else "OFFLINE/STALE"}',(650,48),cv2.FONT_HERSHEY_SIMPLEX,.48,(0,255,0) if grip_ok else (0,0,255),1,cv2.LINE_AA)
            if reasons:
                cv2.rectangle(combined,(0,65),(1279,96),(0,0,180),-1)
                cv2.putText(combined,('STALE/OFFLINE: '+', '.join(signature))[:120],(8,87),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),1,cv2.LINE_AA)
            if state=='PENDING' and ep:
                state_text='INVALID: S refuses save / D discard' if ep.problems() else 'S save / D discard'
                cv2.rectangle(combined,(0,440),(1279,479),(0,0,0),-1)
                cv2.putText(combined,state_text,(10,466),cv2.FONT_HERSHEY_SIMPLEX,.65,(0,200,255),2,cv2.LINE_AA)
            if time.monotonic()<notice_until:
                cv2.putText(combined,notice[:110],(10,420),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,255,255),1,cv2.LINE_AA)
            cv2.imshow(WINDOW,combined)
            key=cv2.waitKey(1)&0xff
            if key==ord(' ') and not args.self_test:
                if state=='IDLE':
                    if reasons:
                        notice='Cannot start: required source offline or stale';notice_until=time.monotonic()+3
                        print('\033[31m不能开始录制：'+'; '.join(reasons)+'\033[0m',flush=True)
                    else:
                        ep=Episode(args.task,args.fps);state='REC';next_sample=time.monotonic_ns()
                        print('REC started',flush=True)
                elif state=='REC':
                    ep.finish();state='PENDING';print(f'PENDING: {len(ep.frames)} snapshots; press s to encode and save',flush=True)
            elif key==ord('s') and state=='PENDING' and not args.self_test:
                try:
                    path,meta=save_episode(ep,serials,args.output)
                    print(f'SAVED {path} frames={meta["num_frames"]} max_skew_ms={meta["max_skew_ms"]}',flush=True)
                    notice=f'Saved {path.name}'
                    notice_until=time.monotonic()+4;ep=None;state='IDLE'
                except Exception as exc:
                    notice=str(exc);notice_until=time.monotonic()+4
                    print(f'\033[31m保存失败: {exc}\033[0m',flush=True)
            elif key==ord('d') and state=='PENDING':
                ep=None;state='IDLE';print('PENDING episode discarded',flush=True)
            elif key==ord('q'):
                if state!='IDLE' and time.monotonic()>quit_armed_until:
                    quit_armed_until=time.monotonic()+3;notice='Unsaved data: press q again to discard and quit';notice_until=quit_armed_until
                    print('未保存数据：3 秒内再按 q 放弃并退出。',flush=True)
                else:shutdown.set()
            if args.self_test and time.monotonic()-started>=args.self_test_seconds:
                break
            time.sleep(.004)
    finally:
        shutdown.set()
        for c in cameras:c.join(timeout=3)
        executor.shutdown(timeout_sec=2);spin_thread.join(timeout=2)
        node.destroy_node();rclpy.try_shutdown();cv2.destroyAllWindows()
        signal.signal(signal.SIGINT,previous_int)
        if args.self_test:
            print('SELF-TEST camera frames:',{c.source:{'serial':c.serial,'frames':c.frames,'missing_frame_numbers':c.missing,'restarts':c.restarts} for c in cameras},flush=True)
            if any(c.frames<max(3,int(args.self_test_seconds*10)) or c.restarts for c in cameras):
                return 1
    return 0

if __name__=='__main__':
    try:sys.exit(main())
    except Exception as exc:
        print(f'\033[31m录制器启动失败: {exc}\033[0m',file=sys.stderr,flush=True)
        sys.exit(1)
