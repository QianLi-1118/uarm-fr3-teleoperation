import json
import math
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pandas as pd
import pyarrow.parquet as pq
import record_fr3_d405 as r

SERIALS={'wrist_view':'TEST_WRIST','exterior_view':'TEST_EXTERIOR'}


def sample_episode(task='pick up the block',invalid=False):
    ep=r.Episode(task,20.0); start=10_000_000_000
    for i in range(6):
        now=start+i*50_000_000
        # Different views and successive frames expose missing/duplicated frames.
        wrist=np.full((480,640,3),(i*20,30,50),dtype=np.uint8)
        exterior=np.full((480,640,3),(50,i*20,30),dtype=np.uint8)
        vals={'wrist_view':wrist,'exterior_view':exterior,'joint_state':tuple([i*.1]*7),
              'target':tuple([i*.2]*7),'gripper':.01*(i+1)}
        data={s:(now-j*1_000_000,vals[s]) for j,s in enumerate(r.SOURCES)}
        if invalid and i==1:data['gripper']=(now-r.AGE_LIMIT_NS['gripper']-1_000_000,vals['gripper'])
        ages,skew,reasons=r.assess(now,data,{s:None for s in r.SOURCES})
        ep.append(now,data,ages,skew,reasons)
    ep.finish();return ep


class RecorderTests(unittest.TestCase):
    def test_order_and_arrival_age(self):
        names=list(reversed(r.NAMES)); values=list(reversed(range(7)))
        self.assertEqual(r.ordered_positions(SimpleNamespace(name=names,position=values),r.NAMES),tuple(float(i) for i in range(7)))
        with self.assertRaises(ValueError):r.ordered_positions(SimpleNamespace(name=names,position=[math.nan]*7),r.NAMES)
        now=1_000_000_000
        data={s:(now-i*1_000_000,'x') for i,s in enumerate(r.SOURCES)}
        self.assertEqual(r.assess(now,data,{s:None for s in r.SOURCES})[1],4.0)
        data['gripper']=(now-r.AGE_LIMIT_NS['gripper']-1_000_000,'x')
        self.assertTrue(r.assess(now,data,{s:None for s in r.SOURCES})[2])

    def test_two_saves_restart_and_integrity(self):
        with tempfile.TemporaryDirectory(prefix='gr00t_recorder_test_') as t:
            root=Path(t)/'dataset'
            # A separate interpreter for each save proves restart/resume rather than in-process state.
            for n in range(2):
                subprocess.run([sys.executable,__file__,'--write-one',str(root)],check=True)
            eps=[json.loads(x) for x in (root/'meta/episodes.jsonl').read_text().splitlines()]
            tasks=[json.loads(x) for x in (root/'meta/tasks.jsonl').read_text().splitlines()]
            info=json.loads((root/'meta/info.json').read_text())
            modality=json.loads((root/'meta/modality.json').read_text())
            self.assertEqual([e['episode_index'] for e in eps],[0,1])
            self.assertEqual(tasks,[{'task_index':0,'task':'pick up the block'}])
            self.assertEqual((info['total_episodes'],info['total_frames'],info['total_tasks'],info['total_videos']),(2,10,1,4))
            self.assertEqual(modality,r.MODALITY)
            all_indices=[]
            for i in range(2):
                path=root/f'data/chunk-000/episode_{i:06d}.parquet'
                table=pq.read_table(path); df=pd.read_parquet(path)
                self.assertEqual(set(df.columns),{'observation.state','action','timestamp','annotation.human.task_description','task_index','episode_index','index','next.reward','next.done'})
                self.assertEqual(len(df),5)
                self.assertEqual(str(table.schema.field('action').type),'fixed_size_list<element: float>[8]')
                np.testing.assert_allclose(np.stack(df['observation.state'])[:,7],[.01,.02,.03,.04,.05])
                np.testing.assert_allclose(np.stack(df['action'])[:,7],[.02,.03,.04,.05,.06])
                np.testing.assert_allclose(df['timestamp'],np.arange(5)/20)
                self.assertEqual(df['next.done'].tolist(),[False]*4+[True])
                all_indices.extend(df['index'].tolist())
                for view in ('wrist_view','exterior_view'):
                    video=root/f'videos/chunk-000/observation.images.{view}/episode_{i:06d}.mp4'
                    out=subprocess.check_output(['ffprobe','-v','error','-count_frames','-select_streams','v:0','-show_entries','stream=nb_read_frames,codec_name,pix_fmt','-of','json',str(video)],text=True)
                    stream=json.loads(out)['streams'][0]
                    self.assertEqual(int(stream['nb_read_frames']),len(df))
                    self.assertEqual((stream['codec_name'],stream['pix_fmt']),('h264','yuv420p'))
                    print(f'{video.name} {view}: {stream["nb_read_frames"]} video frames = {len(df)} parquet rows')
            self.assertEqual(all_indices,list(range(10)))
            self.assertFalse(list(root.rglob('*.jpg')))
            self.assertFalse(list(root.glob('.episode_tmp_*')))
            self.assertFalse((root/'.pending_episode.json').exists())
            print('Restart resume: episode indexes 0,1; global indexes 0..9; tasks deduplicated; modality valid; no JPG')

    def test_reject_invalid_without_dataset(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t)/'should_not_exist'
            with self.assertRaisesRegex(RuntimeError,'save refused'):
                r.save_episode(sample_episode(invalid=True),SERIALS,root)
            self.assertFalse(root.exists())
            print('Invalid stale gripper episode rejected; no dataset files written')

    def test_interrupted_commit_recovers_without_duplicate(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t)/'dataset'; ep=sample_episode()
            real_write=r._atomic_write
            def fail_info(path,content):
                if path.name=='info.json':raise OSError('simulated interrupted metadata write')
                return real_write(path,content)
            with patch.object(r,'_atomic_write',side_effect=fail_info):
                with self.assertRaisesRegex(OSError,'simulated interrupted'):
                    r.save_episode(ep,SERIALS,root)
            self.assertTrue((root/'.pending_episode.json').exists())
            path,meta=r.save_episode(ep,SERIALS,root)
            self.assertEqual(meta['episode_index'],0)
            self.assertEqual(len(r.check_dataset(root,20.0)[0]),1)
            self.assertFalse((root/'.pending_episode.json').exists())
            print('Interrupted commit recovered; retry did not duplicate episode')

    def test_tasks_deduplicate_and_fps_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as t:
            root=Path(t)/'dataset'
            for task in ('pick block','place block','pick block'):
                r.save_episode(sample_episode(task=task),SERIALS,root)
            tasks=r._read_jsonl(root/'meta/tasks.jsonl')
            self.assertEqual(tasks,[{'task_index':0,'task':'pick block'},
                                    {'task_index':1,'task':'place block'}])
            for i,idx in enumerate((0,1,0)):
                df=pd.read_parquet(root/f'data/chunk-000/episode_{i:06d}.parquet')
                self.assertTrue((df['task_index']==idx).all())
                self.assertTrue((df['annotation.human.task_description']==idx).all())
            with self.assertRaisesRegex(RuntimeError,'incompatible'):
                r.check_dataset(root,30.0)
            print('Multiple task indexes assigned/deduplicated; fps mismatch refused')


if __name__=='__main__':
    if len(sys.argv)==3 and sys.argv[1]=='--write-one':
        episodes,tasks=r.check_dataset(sys.argv[2],20.0)
        print(f'Restarted process sees episodes={len(episodes)} frames={sum(x["length"] for x in episodes)}')
        print(r.save_episode(sample_episode(),SERIALS,sys.argv[2]))
    else:unittest.main()
