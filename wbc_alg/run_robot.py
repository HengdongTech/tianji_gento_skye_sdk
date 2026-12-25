#!/usr/bin/env python3
"""200 Hz streaming runner. Dry runs require no ROS."""
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
import argparse
import gc
import signal
import sys
import time
from pathlib import Path
import h5py
import numpy as np
from scipy.spatial.transform import Rotation
from robot import Robot
from realtime import Controller, DT, blend, distance

HERE = Path(__file__).resolve().parent
for folder in (HERE, HERE.parent/'scripts'/'tcp_ik'):
    sys.path.insert(0, str(folder))
from replay_wholebody_ik_v6 import Clock, check_tracking, live_client


def recorded_q(x): return np.r_[x[16],x[18],x[17],x[:7],x[8:15]]
def command(q, start):
    x = start.copy(); x[16], x[18], x[17] = q[:3]; x[:7] = q[3:10]; x[8:15] = q[10:]; return x

class EpisodeSource:
    def __init__(self, path, hz=30, speed=.5, seconds=None):
        with h5py.File(path, 'r') as f:
            keys = next(k for k in (('states/values','states/timestamp_ns'),('actions/values','actions/timestamp_ns'),('action','timestamps/action_ns')) if k[0] in f)
            self.states = np.asarray(f[keys[0]][:], float)
            ts = np.asarray(f[keys[1]][:], np.int64)
        if self.states.ndim != 2 or self.states.shape[1] != 21 or len(ts) != len(self.states) or len(ts)<2 or not np.isfinite(self.states).all() or np.any(np.diff(ts)<=0): raise ValueError('invalid episode states')
        self.t = (ts-ts[0])*1e-9; self.hz=hz; self.speed=speed; self.seconds=seconds
        self.robot=Robot(); self.first=self.robot.kinematics(recorded_q(self.states[0]))[0]
        self.origin=None; self.next=0.; self.done=False
    def poll(self, now):
        if self.done: return None
        if self.origin is None: self.origin=now
        elapsed = now-self.origin
        if elapsed+1e-9 < self.next: return None
        t = min(elapsed*self.speed, self.t[-1])
        i = min(np.searchsorted(self.t,t,side='right')-1, len(self.t)-2); i=max(0,i)
        a=self.robot.kinematics(recorded_q(self.states[i]))[0]
        b=self.robot.kinematics(recorded_q(self.states[i+1]))[0]
        target=blend(a,b,(t-self.t[i])/(self.t[i+1]-self.t[i]))
        self.next = (int(elapsed*self.hz)+1)/self.hz
        if t>=self.t[-1] or (self.seconds is not None and elapsed>=self.seconds): self.done=True
        return target

class SimulatedRobot:
    def __init__(self, initial, lag_ms=0):
        self.state=initial.copy(); self.queue=[]; self.lag=lag_ms/1000; self.joint_state=None
    def feedback(self, wait=False):
        now=time.monotonic()
        while self.queue and self.queue[0][0]<=now: self.state=self.queue.pop(0)[1]
        return self.state.copy()
    def send(self, cmd):
        self.queue.append((time.monotonic()+self.lag,cmd.copy())); return cmd.copy()
    def set_input(self, mode): return True


class Stop:
    """First request: planned brake. Second: raise and stop sending."""
    count = 0
    def __call__(self, *_):
        self.count += 1
        if self.count > 1: raise KeyboardInterrupt


def loop(node, clock, source, controller, start=None, log=None, stop=None):
    stop = stop or Stop()
    start = node.feedback(wait=True) if start is None else start.copy()
    last=start.copy()
    if log is None: log={k:[] for k in ('t','target','command','feedback','stamps','step_time','flags','lateness','source_target')}
    requested=False; origin=time.monotonic(); braking=False; immediate=False; reason='completed'; finished=None; stalled=[]
    old_gc=gc.isenabled(); gc.disable()
    def tick(q, target, flags, elapsed, step_time, state):
        nonlocal last, immediate
        cmd=command(q,start)
        lateness=max(0., time.monotonic() - (clock.deadline + DT)) if hasattr(clock, 'deadline') else 0.
        try:
            try: clock.wait()
            except RuntimeError as exc:
                # The computer hung: still send this command, so motion stays continuous, then brake.
                stalled.append(str(exc)); clock.last=clock.deadline=time.monotonic()
            last=node.send(cmd)
        except BaseException:
            immediate=True
            raise
        stamp=getattr(getattr(getattr(node,'joint_state',None),'header',None),'stamp',None)
        ns=stamp.sec*10**9+stamp.nanosec if stamp is not None else -1
        for k,v in zip(log,(elapsed,target.copy(),last.copy(),state.copy(),ns,step_time,flags,lateness,controller.accepted.copy())): log[k].append(v)
    try:
        duration=controller.approach(source.first)
        for _ in range(50):
            if stop.count: raise KeyboardInterrupt
            state=node.feedback(); check_tracking(state,start,start=True)
            if np.any(np.abs(recorded_q(state)-recorded_q(start))>controller.speed*DT): raise RuntimeError('start moved during initialization')
            tick(recorded_q(start),controller.start,8,time.monotonic()-origin,0.,state)
        requested=True
        if not node.set_input(3): raise RuntimeError('set_input(3) failed')
        if hasattr(clock, 'deadline'):
            clock.last = clock.deadline = time.monotonic()
        phase='approach'; approach_origin=None
        while True:
            try:
                state=node.feedback(); check_tracking(state,last)
            except BaseException:
                immediate=True; raise
            if stop.count: reason='interrupted'; braking=True; break
            if stalled: reason=stalled[0]; braking=True; break
            now=time.monotonic()
            try:
                if phase=='approach':
                    if approach_origin is None: approach_origin=now
                    if now-approach_origin>=duration: phase='source'
                if phase=='source':
                    target=source.poll(now)
                    if target is not None: controller.set_target(target, now)
                    if controller.expired: raise RuntimeError('target expired')
                begin=time.perf_counter(); q=controller.step(now); elapsed_step=time.perf_counter()-begin
                if controller.expired: raise RuntimeError('target expired')
                if phase=='source' and source.done:
                    # Let the hands arrive, then brake: the torso may still be drifting back to its rest posture.
                    if finished is None: finished=now
                    elif now-finished>=1.: braking=True; break
                tick(q,controller.filtered,int(controller.stale)+2*int(controller.expired),now-origin,elapsed_step,state)
            except Exception as exc:
                if immediate: raise
                reason=f'{type(exc).__name__}: {exc}'; braking=True; break
        if braking:
            while True:
                try:
                    state=node.feedback(); check_tracking(state,last)
                    begin=time.perf_counter(); q=controller.brake(); elapsed_step=time.perf_counter()-begin
                    if q is None: break
                    tick(q,controller.filtered,4,time.monotonic()-origin,elapsed_step,state)
                except BaseException:
                    immediate=True; raise
    finally:
        if requested:
            try:
                if not node.set_input(0): raise RuntimeError('service returned failure')
            except BaseException as exc:
                print(f'FAILED TO RESTORE INPUT 0: {exc}',file=sys.stderr)
                raise
        if old_gc: gc.enable()
    log['reason']=reason; log['immediate']=immediate
    return log


def main(argv=None):
    p=argparse.ArgumentParser(); p.add_argument('episode'); p.add_argument('--execute',action='store_true'); p.add_argument('--log',type=Path); p.add_argument('--speed',type=float,default=.5); p.add_argument('--seconds',type=float); p.add_argument('--source-hz',type=float,default=30); p.add_argument('--filter',type=float,nargs='?',const=10.,default=0.,metavar='HZ',help='smooth hand targets (10 Hz when no value is given); off by default'); p.add_argument('--collision',action='store_true'); p.add_argument('--simulate-lag-ms',type=float,default=0)
    args=p.parse_args(argv)
    if args.execute and not args.log: p.error('--execute requires --log')
    if args.log and (args.log.suffix!='.npz' or args.log.exists() or not args.log.parent.is_dir()): p.error('--log must be a new .npz in an existing directory')
    if not 0<args.speed<=1 or not 0<args.source_hz<=200 or (args.seconds is not None and args.seconds<=0) or args.simulate_lag_ms<0 or not 0<=args.filter<=30: p.error('invalid speed, source rate, duration, lag or filter')
    print('Input filter:', f'{args.filter:g} Hz' if args.filter else 'OFF (raw targets)')
    print('Collision avoidance:', 'ON' if args.collision else 'OFF — WARNING: no self-collision avoidance',flush=True)
    source=EpisodeSource(args.episode,args.source_hz,args.speed,args.seconds)
    node=None; rclpy=None
    if args.execute:
        if input('Type MOVE to enable robot motion: ')!='MOVE': raise SystemExit('cancelled')
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        args.max_angular_step=.013; args.max_lift_step=.0013; args.max_gripper_step=.04; args.state_timeout=20
        node=live_client(args)
    else: node=SimulatedRobot(source.states[0],args.simulate_lag_ms)
    stop=Stop(); signal.signal(signal.SIGTERM,stop); signal.signal(signal.SIGINT,stop)
    log={k:[] for k in ('t','target','command','feedback','stamps','step_time','flags','lateness','source_target')}
    failure=None; controller=None
    try:
        start=node.feedback(wait=True); controller=Controller(recorded_q(start),args.collision,args.filter)
        loop(node,Clock(),source,controller,start,log,stop)
    except (Exception, KeyboardInterrupt) as exc:
        failure=f'{type(exc).__name__}: {exc}'
        log['reason']=failure
    finally:
        if args.execute:
            node.destroy_node(); rclpy.shutdown()
        if args.log and log is not None:
            with args.log.open('xb') as f: np.savez_compressed(f,**log)
    if not log['step_time']:
        print(failure or 'no ticks completed', file=sys.stderr)
        return 1
    times=np.asarray(log['step_time'])[np.asarray(log['flags'])!=8]*1000; t=np.asarray(log['t']); missed=int(np.sum(np.asarray(log['lateness'])>.005))
    if not len(times):
        print(failure or 'no controller ticks completed', file=sys.stderr)
        return 1
    model=Robot(); errors=[distance(model.kinematics(recorded_q(f))[0], target) for f,target in zip(log['feedback'],log['target'])]
    d,a=np.max(errors,axis=0) if errors else (0.,0.)
    print(f"{log['reason']}; ticks {len(t)}; step ms mean/p99/max {np.mean(times):.3f}/{np.percentile(times,99):.3f}/{np.max(times):.3f}; missed ticks {missed}; hand error max {d*1000:.3f} mm / {np.rad2deg(a):.3f} deg")
    return 0 if failure is None and log['reason']=='completed' else 1

if __name__=='__main__': sys.exit(main())
