import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch
from types import SimpleNamespace
import yaml
import uarm_fr3_bridge as b

class FakePort:
    def __init__(self, *args, mode='jump', **kwargs):
        self.sent=[]; self.mode=mode
    def __enter__(self): return self
    def __exit__(self,*args): pass
    def reset_input_buffer(self): pass
    def write(self,data): self.sent.append(data)
    def read_until(self,*args):
        idx=len(self.sent)-1
        if self.mode=='disconnect' and idx>=7: raise OSError('USB disconnected')
        sid=idx%7
        val=1600 if idx>=7 and sid==0 else 1500
        return f'#{sid:03d}P{val:04d}!'.encode()

class BridgeTests(unittest.TestCase):
    def test_only_selected_axis_moves_and_initial_is_exact(self):
        q=[.37,-.55,.22,-1.5,.14,1.4,.26]
        ref=[1500.0]*7; scale=[.002]*7; signs=[1,1,1,-1,1,1,1]
        self.assertEqual(b.relative_target(ref,ref,q,signs,scale,{1}),q)
        raw=[1510,1600,1500,1700,1500,1500,1500]
        target=b.relative_target(raw,ref,q,signs,scale,{1})
        self.assertAlmostEqual(target[0],q[0]+.01)
        self.assertEqual(target[1:],q[1:])
        self.assertAlmostEqual(b.relative_target(raw,ref,q,signs,scale,{4})[3],q[3]-.35)
    def test_deadband_is_exactly_zero_and_continuous(self):
        q=[0.0]*7; ref=[1000]*7; signs=[1]*7; scales=[.001]*7
        for offset in (-10,-7,0,7,10):
            raw=ref[:]; raw[0]+=offset
            self.assertEqual(b.relative_target(raw,ref,q,signs,scales,{1})[0],0.0)
        raw=ref[:]; raw[0]+=11
        self.assertAlmostEqual(b.relative_target(raw,ref,q,signs,scales,{1})[0],.001)
        raw[0]=989
        self.assertAlmostEqual(b.relative_target(raw,ref,q,signs,scales,{1})[0],-.001)
    def test_median_removes_one_frame_spike(self):
        frames=[[1500]*7,[1520]+[1500]*6,[1500]*7]
        self.assertEqual(b.median_frame(frames),[1500]*7)
    def test_config_rejects_duplicate_ids(self):
        config=yaml.safe_load(Path('uarm_config.yaml').read_text())
        config['axes'][1]['servo_id']=config['axes'][0]['servo_id']
        with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8') as f:
            yaml.safe_dump(config,f); f.flush()
            with self.assertRaises(ValueError): b.load_settings(f.name)
    def test_jump_latched_and_only_queries_sent(self):
        fake=FakePort()
        with patch.object(b.serial,'Serial',return_value=fake):
            reader=b.SerialReader('/fake',115200,list(range(7)),80)
            reader.start(); reader.thread.join(2)
            _,error,_=reader.get()
        self.assertIn('jump',error)
        self.assertTrue(all(x.endswith(b'PRAD!') for x in fake.sent))
    def test_disconnect_is_latched(self):
        fake=FakePort(mode='disconnect')
        with patch.object(b.serial,'Serial',return_value=fake):
            reader=b.SerialReader('/fake',115200,list(range(7)),80)
            reader.start(); reader.thread.join(2)
            _,error,_=reader.get()
        self.assertIn('USB disconnected',error)
    def test_tick_first_target_matches_state(self):
        q=[.37,-.55,.22,-1.5,.14,1.4,.26]
        now=time.monotonic()
        sent=[]
        fake=SimpleNamespace(targets_enabled=True, shutdown_requested=SimpleNamespace(is_set=lambda:False),
            fault=None, reader=SimpleNamespace(get=lambda:((now,now,[1500]*7),None,[])),
            args=SimpleNamespace(max_sample_age=.12,active_joints={1},enable_gripper=False),q_received=now,
            get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=123,to_msg=lambda: __import__('builtin_interfaces.msg',fromlist=['Time']).Time(sec=1))),
            last_ros_ns=0,tracking=False,q0=q[:],q=q[:],raw0=[1500]*7,signs=[1]*7,
            scales=[.002]*7,first_sent=False,pub=SimpleNamespace(publish=sent.append),
            frames_published=0,last_log=now)
        b.Bridge.tick(fake)
        self.assertIsNone(fake.fault)
        self.assertEqual(list(sent[0].position),q)
    def test_tick_rejects_disconnected_or_stale_serial(self):
        now=time.monotonic()
        for data,error,expected in [
            (None,'USB disconnected','USB disconnected'),
            ((now-0.20,now-0.15,[1500]*7),None,'stale')]:
            fake=SimpleNamespace(targets_enabled=True,shutdown_requested=SimpleNamespace(is_set=lambda:False),
                fault=None,reader=SimpleNamespace(get=lambda:(data,error,[])),
                args=SimpleNamespace(max_sample_age=.12))
            b.Bridge.tick(fake)
            self.assertIn(expected,fake.fault)

if __name__=='__main__': unittest.main()
