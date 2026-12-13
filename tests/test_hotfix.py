"""Regression checks for the event hotfix; no hardware access."""
import copy
import io
import json
from pathlib import Path
import queue
import threading
import time
import types
import unittest
from unittest.mock import patch
import numpy as np
from hexapod.control import Controller
from hexapod.gait import Gait
from hexapod.kinematics import load_config, neutral_feet
from hexapod.sensors import camera_worker, FrameRate
from hexapod.server import Handler, Runtime
from hexapod.tuning import apply_motion_profile
from scripts.check_walk import SimulatedLink
ROOT = Path(__file__).resolve().parents[1]


class HotfixTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(ROOT/'config/robot.team-csv-draft.json')
        self.settings = json.loads((ROOT/'config/runtime.json').read_text())

    def test_fast_profile_does_not_mutate_existing_settings(self):
        old = copy.deepcopy(self.settings)
        fast = apply_motion_profile(self.settings, 'fast')
        self.assertEqual(old, self.settings)
        self.assertEqual(fast['motion']['gaits']['wave'], old['motion']['gaits']['wave'])
        self.assertEqual(fast['motion']['pulse_rate_limit_us_s'], 1600)
        self.assertEqual(fast['motion']['gaits']['tripod']['speed_mps'], .1)

    def test_fast_forward_with_camera_gait_selection_and_stop(self):
        settings = apply_motion_profile(self.settings, 'fast')
        cfg = copy.deepcopy(self.config)
        cfg['validated_terrains'] = ['flat','rough']
        c = Controller(cfg, 'hardware', SimulatedLink(), settings)
        c.arm('hotfix-test', 10)
        for i in range(1, 901):
            now = 10+i*.02
            c.terrain('flat', .99, now, now)
            c.command(dict(owner=c.owner, generation=c.generation, seq=i,
                           ticket=int(now*10), velocity=[.1,0,0] if i<700 else [0,0,0]), now)
            c.tick(.02, now)
            self.assertFalse(c.fault, c.fault)
            self.assertTrue(c.armed)
            self.assertLessEqual(c.last_pulse_step, 32)
        self.assertEqual(c.gait.name, 'tripod')
        self.assertFalse(c.gait.active)

    def test_delayed_tick_never_spends_two_actuator_budgets(self):
        c = Controller(self.config, 'manual', SimulatedLink(), apply_motion_profile(self.settings,'fast'))
        c.select_gait('tripod'); c.arm('hotfix-test', 10)
        now = 10
        for i in range(1,301):
            dt = .045 if i%4 == 0 else .02
            now += dt
            c.command(dict(owner=c.owner,generation=c.generation,seq=i,ticket=int(now*10),velocity=[.1,0,0]),now)
            c.tick(dt, now)
            self.assertFalse(c.fault, c.fault)
            self.assertLessEqual(c.last_pulse_step,32)

    def test_camera_error_response_does_not_hold_motor_lock(self):
        runtime = Runtime(self.config)
        handler = Handler.__new__(Handler)
        handler.server = types.SimpleNamespace(runtime=runtime)
        handler.authorized = lambda: True
        for path in ('/api/camera.jpg','/api/missing','/api/status'):
            handler.path = path
            acquired = []
            def reply(*args):
                def check():
                    ok = runtime.lock.acquire(timeout=.1)
                    acquired.append(ok)
                    if ok: runtime.lock.release()
                thread = threading.Thread(target=check)
                thread.start(); thread.join()
            handler.reply = reply
            handler.do_GET()
            self.assertEqual(acquired, [True], path)

    def test_stream_writes_outside_motor_and_camera_locks(self):
        runtime = Runtime(self.config)
        runtime.consume(dict(kind='camera',jpeg=b'jpeg-test',monotonic=time.monotonic()),time.monotonic())
        handler = Handler.__new__(Handler)
        handler.server = types.SimpleNamespace(runtime=runtime)
        handler.send_response = handler.send_header = handler.end_headers = lambda *a: None
        handler.connection = types.SimpleNamespace(setsockopt=lambda *a: None)
        acquired = []
        def write(data):
            def check():
                for lock in (runtime.lock, runtime.camera_condition):
                    ok = lock.acquire(timeout=.1); acquired.append(ok)
                    if ok: lock.release()
            t=threading.Thread(target=check);t.start();t.join()
            self.assertIn(b'Content-Length: 9', data)
            self.assertIn(b'jpeg-test', data)
            runtime.quit.set()
        handler.wfile = types.SimpleNamespace(write=write,flush=lambda:None)
        handler.stream_camera()
        self.assertEqual(acquired,[True,True])

    def test_clone_keeps_trial_foot_arrays_independent(self):
        gait=Gait(neutral_feet(self.config));gait.update(.02,[.02,0,0],'tripod')
        before=gait.feet.copy();trial=gait.clone();trial.update(.02,[.02,0,0],'tripod')
        np.testing.assert_array_equal(gait.feet,before)
        self.assertFalse(np.shares_memory(gait.feet,trial.feet))

    def test_frame_rate_counts_intervals(self):
        rate=FrameRate()
        for n in range(31): rate.tick(n/30)
        self.assertAlmostEqual(rate.fps,30)

    def run_camera(self, model_error=False):
        stop=threading.Event();output=queue.Queue(maxsize=256);created=[]
        class Camera:
            camera_controls={}  # Fixed-focus camera: no AfMode.
            def __init__(self): self.index=0;created.append(self)
            def create_video_configuration(self, **kw): self.config=kw;return kw
            def configure(self,cfg):pass
            def start(self):pass
            def stop(self):pass
            def close(self):pass
            def capture_request(self):
                time.sleep(1/30);self.index+=1;stamp=self.index
                return types.SimpleNamespace(make_array=lambda _:np.zeros((120,160,3),dtype=np.uint8),
                    get_metadata=lambda:{'SensorTimestamp':stamp},release=lambda:None)
        class Model:
            def predict(self,bgr):time.sleep(.20);return 'flat',.99
        def load(settings):
            if model_error:raise RuntimeError('test missing model')
            time.sleep(.15);return Model()
        modules={'picamera2':types.SimpleNamespace(Picamera2=Camera),
                 'libcamera':types.SimpleNamespace(controls=types.SimpleNamespace()),
                 'hexapod.pretrained':types.SimpleNamespace(load_classifier=load)}
        with patch.dict('sys.modules',modules):
            t=threading.Thread(target=camera_worker,args=({'vision':{'resolution':[160,120]}},self.config,output,stop))
            t.start();time.sleep(1.3);stop.set();t.join(3)
        self.assertFalse(t.is_alive())
        events=[]
        while not output.empty():events.append(output.get_nowait())
        frames=[e for e in events if e['kind']=='camera']
        self.assertGreaterEqual(len(frames),25,events)
        self.assertGreater(frames[-1]['preview_fps'],20)
        self.assertNotIn('AfMode',created[0].config['controls'])
        self.assertEqual(created[0].config['controls']['FrameDurationLimits'],(33333,33333))
        return events

    def test_slow_ml_does_not_limit_preview_to_ml_fps(self):
        events=self.run_camera()
        predictions=[e for e in events if e['kind']=='terrain']
        self.assertGreaterEqual(len(predictions),3)
        self.assertFalse([e for e in events if e['kind']=='error'])

    def test_missing_model_keeps_camera_preview_alive(self):
        events=self.run_camera(model_error=True)
        self.assertTrue(any(e.get('sensor')=='inference' for e in events))

if __name__=='__main__':unittest.main()
