import contextlib
import io
import subprocess
import sys
from pathlib import Path
import unittest
from unittest.mock import patch
import numpy as np
from realtime import Controller, DT
import tempfile
import h5py
from run_robot import EpisodeSource, Stop, loop, command, main

Q = np.r_[.55, np.deg2rad([-20, 0]), np.tile(np.deg2rad([0, 0, 0, -45, 0, 0, 0]),2)]
START = command(Q, np.zeros(21))

class FakeTime:
    def __init__(self): self.t=0.
    def now(self): return self.t
    def wait(self): self.t+=DT

class Node:
    def __init__(self, clock, lag=0, fail=False): self.clock=clock; self.start=START.copy(); self.pending=[]; self.state=self.start.copy(); self.lag=lag; self.modes=[]; self.sent=[]; self.fail=fail
    def feedback(self, wait=False):
        while self.pending and self.pending[0][0]<=self.clock.t: self.state=self.pending.pop(0)[1]
        if self.fail and 3 in self.modes: raise RuntimeError('feedback lost')
        return self.state.copy()
    def send(self,x): self.sent.append(x.copy()); self.pending.append((self.clock.t+self.lag,x.copy())); return x.copy()
    def set_input(self,m): self.modes.append(m); return True

class Source:
    def __init__(self, first, bad=False): self.first=first.copy(); self.done=False; self.i=0; self.bad=bad
    def poll(self,now):
        self.i+=1
        if self.i==1:
            t=self.first.copy(); t[:,0,3]+=.02; return t
        if self.bad and self.i==2:
            t=self.first.copy(); t[0,0,3]=np.nan; return t
        if self.i>100: self.done=True
        return None

class Tests(unittest.TestCase):
    def test_validation_and_brake(self):
        c=Controller(Q); target=c.start.copy(); target[0,0,3]+=1
        with self.assertRaises(ValueError): c.set_target(target,0)
        target=c.start.copy(); target[0,0,3]=np.nan
        with self.assertRaises(ValueError): c.set_target(target,0)
        c.w.qd_prev[:]=.1
        for _ in range(100):
            if c.brake() is None: break
        self.assertIsNone(c.brake())
    def test_irregular_arrivals(self):
        for hz in (10,30,50):
            c=Controller(Q); before=c.w.qd_prev.copy(); due=0.
            for i in range(120):
                now=i*DT
                if now>=due:
                    target=c.start.copy(); target[0,0,3]+=.005*np.sin(2*now)
                    c.set_target(target,now); due=now+(1/hz)*(1.1 if i%2 else .9)
                c.step(now)
                self.assertTrue(np.all(np.abs(c.w.qd_prev-before)<=c.acc*DT+1e-6)); before=c.w.qd_prev.copy()
    def test_filter_is_optional(self):
        lag=[]
        for cutoff in (0.,10.):
            c=Controller(Q,cutoff=cutoff); target=c.start.copy(); target[:,2,3]+=.02; c.set_target(target,0)
            for i in range(4): c.step(i*DT)
            lag.append(np.abs(c.filtered-c.interpolated(3*DT)).max())
        self.assertEqual(lag[0],0); self.assertGreater(lag[1],.001)
    def test_sensor_noise_at_start(self):
        clock=FakeTime(); node=Node(clock); c=Controller(Q); rng=np.random.default_rng(0); original=node.feedback
        node.feedback=lambda wait=False: original(wait)+rng.normal(0,3e-4,21)
        with patch('run_robot.time.monotonic',clock.now): log=loop(node,clock,Source(c.start),c,START)
        self.assertEqual(log['reason'],'completed')
    def test_stall_brakes_smoothly(self):
        clock=FakeTime(); node=Node(clock); c=Controller(Q); wait=clock.wait; calls=[0]
        def stall():
            calls[0]+=1
            if calls[0]==400: clock.t+=.04; raise RuntimeError('publisher stalled')
            wait()
        clock.wait=stall; clock.last=clock.deadline=0.
        source=Source(c.start); source.first[:,0,3]+=.05
        with patch('run_robot.time.monotonic',clock.now): log=loop(node,clock,source,c,START)
        self.assertIn('stalled',log['reason']); self.assertEqual(node.modes,[3,0]); self.assertIsNone(c.brake())
        v=np.diff([np.r_[x[16],x[18],x[17],x[:7],x[8:15]] for x in node.sent],axis=0)/DT
        self.assertTrue(np.all(np.abs(np.diff(v,axis=0))<=c.acc*DT+1e-5)); self.assertGreater(np.abs(v).max(),.01)
    def test_episode_layouts(self):
        with tempfile.TemporaryDirectory() as d:
            for a,b in (('states/values','states/timestamp_ns'),('actions/values','actions/timestamp_ns'),('action','timestamps/action_ns')):
                with h5py.File(d+'/e.hdf5','w') as f: f[a]=np.tile(START,(5,1)); f[b]=np.arange(5)*10**7
                self.assertEqual(EpisodeSource(d+'/e.hdf5').states.shape,(5,21))
    def test_ctrl_c_brakes(self):
        stop=Stop()
        clock=FakeTime(); node=Node(clock); c=Controller(Q); source=Source(c.start)
        original=source.poll
        def interrupted(now):
            if source.i==35: stop()
            return original(now)
        source.poll=interrupted
        with patch('run_robot.time.monotonic',clock.now): log=loop(node,clock,source,c,START,None,stop)
        v=np.diff([np.r_[x[16],x[18],x[17],x[:7],x[8:15]] for x in node.sent],axis=0)/DT
        self.assertTrue(np.all(np.abs(np.diff(v,axis=0))<=c.acc*DT+1e-5))
        self.assertEqual(log['reason'],'interrupted'); self.assertEqual(node.modes,[3,0]); self.assertIsNone(c.brake())
        self.assertLess(sum(int(x==4) for x in log['flags'])*DT,1.)
    def test_out_of_range(self):
        q=Q.copy(); q[0]=.4
        with self.assertRaises(ValueError): Controller(q)
    def test_stale(self):
        c=Controller(Q); c.set_target(c.start,0)
        for i in range(420): c.step(i*DT)
        self.assertTrue(c.stale); self.assertTrue(c.expired)
        self.assertLess(np.max(np.abs(c.w.qd_prev)),.001)
    def test_loop_and_feedback_failure(self):
        for lag in (0,.05):
            clock=FakeTime(); node=Node(clock,lag); c=Controller(Q); source=Source(c.start)
            with patch('run_robot.time.monotonic',clock.now): log=loop(node,clock,source,c,START)
            self.assertEqual(node.modes,[3,0]); self.assertEqual(log['reason'],'completed')
            q=np.array([np.r_[x[16],x[18],x[17],x[:7],x[8:15]] for x in node.sent]); v=np.diff(q,axis=0)/DT
            self.assertTrue(np.all(np.abs(v)<=c.speed+1e-6)); self.assertTrue(np.all(np.abs(np.diff(v,axis=0))<=c.acc*DT+1e-5))
        clock=FakeTime(); node=Node(clock,fail=True); c=Controller(Q)
        with patch('run_robot.time.monotonic',clock.now):
            with self.assertRaises(RuntimeError): loop(node,clock,Source(c.start),c,START)
        self.assertEqual(node.modes,[3,0]); self.assertEqual(len(node.sent),50)
    def test_following_error_stops_sending(self):
        clock=FakeTime(); node=Node(clock); c=Controller(Q)
        original=node.feedback
        def feedback(wait=False):
            state=original(wait)
            if 3 in node.modes: state[0]+=1.
            return state
        node.feedback=feedback
        with patch('run_robot.time.monotonic',clock.now):
            with self.assertRaises(RuntimeError): loop(node,clock,Source(c.start),c,START)
        self.assertEqual(len(node.sent),50); self.assertEqual(node.modes,[3,0])
    def test_invalid_target_brakes(self):
        clock=FakeTime(); node=Node(clock); c=Controller(Q)
        with patch('run_robot.time.monotonic',clock.now): log=loop(node,clock,Source(c.start,True),c,START)
        self.assertIn('ValueError',log['reason']); self.assertEqual(node.modes,[3,0]); self.assertIsNone(c.brake())
    def test_regression_dry_run(self):
        episode=Path(__file__).resolve().parents[2]/'regression_trajectories/FlipMoveLeft_20261029_1520/raw_episode_000005.hdf5'
        if not episode.exists(): self.skipTest('regression episode not installed')
        result=subprocess.run([sys.executable,str(Path(__file__).with_name('run_robot.py')),str(episode),'--seconds','3'],capture_output=True,text=True,timeout=20)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
    def test_cli_log_required(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit): main(['unused','--execute'])

if __name__=='__main__': unittest.main()
