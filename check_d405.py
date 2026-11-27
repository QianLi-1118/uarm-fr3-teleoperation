#!/usr/bin/python3
"""Read-only D405 simultaneous color stream check and labeled stills."""
import argparse
import json
import os
from pathlib import Path
import threading
import time
import traceback
import cv2
import numpy as np
import pyrealsense2 as rs

OUT=Path(__file__).resolve().parent/'camera_check'

def info(dev, field):
    key=getattr(rs.camera_info,field)
    return dev.get_info(key) if dev.supports(key) else None

class Capture:
    def __init__(self, serial, fps=30):
        self.serial=serial; self.pipe=rs.pipeline(); self.started=False
        self.fps=fps
        self.first=None; self.last=None; self.previous=None; self.intervals=[]
        self.count=0; self.missing=0; self.repeated=0; self.resets=0
        self.sample=None; self.error=None
    def start(self):
        cfg=rs.config(); cfg.enable_device(self.serial)
        cfg.enable_stream(rs.stream.color,640,480,rs.format.bgr8,self.fps)
        profile=self.pipe.start(cfg); self.started=True
        v=profile.get_stream(rs.stream.color).as_video_stream_profile()
        print('START',self.serial,'actual',v.width(),v.height(),v.fps(),str(v.format()),flush=True)
        if (v.width(),v.height(),v.fps(),v.format())!=(640,480,self.fps,rs.format.bgr8):
            raise RuntimeError('stream did not negotiate requested profile')
    def run(self,begin,end):
        try:
            while time.monotonic()<end:
                frames=self.pipe.wait_for_frames(1500)
                color=frames.get_color_frame()
                now=time.monotonic()
                if not color or now<begin: continue
                n=color.get_frame_number()
                if self.previous is not None:
                    delta=n-self.previous
                    if delta>1: self.missing+=delta-1
                    elif delta==0:self.repeated+=1
                    elif delta<0:self.resets+=1
                    self.intervals.append(now-self.last)
                self.previous=n; self.last=now; self.first=self.first or now
                self.count+=1
                if self.sample is None:
                    self.sample=np.asanyarray(color.get_data()).copy()
        except Exception as e:
            self.error=f'{type(e).__name__}: {e}'
    def summary(self):
        elapsed=(self.last-self.first) if self.first is not None and self.last is not None else 0
        return {'serial':self.serial,'frames':self.count,'fps':(self.count-1)/elapsed if elapsed>0 else 0,
          'missing_frame_numbers':self.missing,'repeated':self.repeated,'frame_number_resets':self.resets,
          'max_interval_ms':max(self.intervals,default=0)*1000,'error':self.error}
    def close(self):
        if self.started:
            try:self.pipe.stop()
            except Exception: pass
            self.started=False

def save_frame(c):
    if c.sample is None:return None
    img=c.sample.copy()
    cv2.rectangle(img,(0,0),(639,55),(0,0,0),-1)
    cv2.putText(img,'D405 SERIAL '+c.serial,(12,38),cv2.FONT_HERSHEY_SIMPLEX,0.83,(0,255,255),2,cv2.LINE_AA)
    path=OUT/(c.serial+'.jpg')
    if not cv2.imwrite(str(path),img): raise RuntimeError(f'cannot save {path}')
    return path

def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--duration',type=float,default=25)
    ap.add_argument('--fps',type=int,choices=[5,15,30],default=30)
    args=ap.parse_args(); OUT.mkdir(parents=True,exist_ok=True)
    devices=[d for d in rs.context().query_devices() if info(d,'name')=='Intel RealSense D405']
    serials=[info(d,'serial_number') for d in devices]
    print('D405 devices:',[(info(d,'serial_number'),info(d,'usb_type_descriptor'),info(d,'physical_port')) for d in devices],flush=True)
    if len(serials)!=2 or len(set(serials))!=2: raise RuntimeError(f'expected two distinct D405 devices; found {serials}')
    caps=[Capture(s,args.fps) for s in serials]; result={'devices':serials,'duration_s':args.duration,'requested_fps':args.fps,'summaries':[]}
    try:
        for c in caps: c.start()
        begin=time.monotonic()+2; end=begin+args.duration
        threads=[threading.Thread(target=c.run,args=(begin,end)) for c in caps]
        for thread in threads:thread.start()
        for thread in threads:thread.join(args.duration+5)
        for c in caps:
            print('RESULT',json.dumps(c.summary(),ensure_ascii=False),flush=True)
            image=save_frame(c)
            if image:print('PREVIEW',image,flush=True)
        if all(c.sample is not None for c in caps):
            images=[cv2.imread(str(OUT/(c.serial+'.jpg'))) for c in caps]
            cv2.imwrite(str(OUT/'two_cameras.jpg'),np.hstack(images))
        result['summaries']=[c.summary() for c in caps]
        if any(t.is_alive() for t in threads):
            raise RuntimeError('capture thread did not finish')
        failures=[s for s in result['summaries'] if s['error'] or s['frames'] < args.duration*(args.fps-.5)
                  or s['missing_frame_numbers'] or s['repeated'] or s['frame_number_resets']
                  or s['max_interval_ms'] > max(100, 3000/args.fps)]
        if failures:
            raise RuntimeError('dual-stream acceptance failed: '+json.dumps(failures,ensure_ascii=False))
        print(f'PASS: both streams met the {args.fps} fps frame-number and delivery checks',flush=True)
    finally:
        for c in caps:c.close()
        with open(OUT/'last_result.json','w',encoding='utf-8') as f:json.dump(result,f,indent=2,ensure_ascii=False)

if __name__=='__main__':
    try:main()
    except Exception as e:
        print('TEST ERROR',type(e).__name__,str(e),flush=True)
        traceback.print_exc()
        raise SystemExit(1)
