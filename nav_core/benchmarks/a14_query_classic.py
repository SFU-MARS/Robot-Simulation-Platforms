"""Simulation-only Gazebo Classic smoke test of the CPU query path.

Run in a personal ROS overlay. Do not connect to a physical robot. Launches a
private local master, checks for a free ROS domain and collects independent truth.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
from time import monotonic

import numpy as np

from benchmarks.a14_query_clock import decide
from benchmarks.a14_query_starts import CPU, Cpu, controller, scene_inputs
from benchmarks.a12_frontend import FixedLevel
from benchmarks.a12_m9_feedback import RowLevel
from nav_core.robots import ROBOTS_DIR
from nav_core.sim import World


class Query:
    def __init__(self, cpu, gate, profile, steps, parallel):
        self.cpu,self.gate,self.p,self.steps=cpu,gate,profile,steps
        self.xy=np.stack(np.meshgrid(*cpu.g.axes()[:2],indexing='ij'),-1)*profile.units.length
        self.cache=RowLevel() if parallel else FixedLevel()
        self.live=None
        self.interventions=0
        self.history=[]

    def __call__(self,x,u,grid):
        start=monotonic()
        level,info=self.cache.update(grid,self.xy,self.p.footprint_radius)
        plane=np.ascontiguousarray(level/self.p.units.length,dtype=np.float32)
        if not np.isfinite(plane).all():
            raise RuntimeError('empty map')
        front_ms=1000*(monotonic()-start)
        try:
            if self.live is None:
                row=decide(self.cpu,self.gate,plane,x,u,self.p.units,self.steps)
            else:
                row=self.live(self.gate,plane,x,u,self.p.units)
        except ValueError as exc:
            raise RuntimeError(str(exc)) from exc
        ms=1000*(monotonic()-start)
        self.history.append(dict(row,front_ms=front_ms,state=x.tolist(),nominal=row.get('nominal',np.atleast_1d(u).tolist()),revision=info['revision'],local_ms=ms))
        if self.live is not None and row['idx']<0:
            raise RuntimeError(row['kind'])
        if row['idx']<0 or ms>50:
            raise RuntimeError('infeasible or late CPU query')
        self.interventions+=int(row['idx']>0)
        return np.asarray(row['cmd']).reshape(1,2)


def run(folder,domain,goal,steps,parallel,stop_radius,fast=False,align=False,limit=None,occluded=False,bounds=None):
    folder=folder.resolve()
    folder.mkdir(exist_ok=False,parents=True)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0))
        port=sock.getsockname()[1]
    os.environ.update(ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY='1',GAZEBO_IP='127.0.0.1',
                      GAZEBO_MASTER_URI=f'http://127.0.0.1:{port}',GAZEBO_MODEL_DATABASE_URI='',
                      ROS_LOG_DIR=str(folder/'ros'),TMPDIR=str(folder),RCUTILS_COLORIZED_OUTPUT='0')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from gazebo_msgs.msg import ModelStates
    from geometry_msgs.msg import Twist
    from fastbrt_nav.nav_node import FastBrtNav
    case=dict(id='classic_query_probe',robot='qbot_forward',focus=[0.,0.],room_half=3. if occluded else 1.8)
    g,op,p,v0,_=scene_inputs(case,(2,1,1))
    cpu=Cpu(CPU,g,op,v0.dynamics_params)
    scene=ROBOTS_DIR.parent/p.world
    if occluded:
        scene=scene.with_name("qbot_occluded.world")
    world=World.from_sdf(scene,p.sensor.height)
    plugin='<plugin name="state" filename="libgazebo_ros_state.so"><update_rate>50</update_rate></plugin>'
    probe=folder/'probe.world'
    probe.write_text(scene.read_text().replace('</world>',plugin+'</world>'))
    # Bootstrap the existing ROS input and rate converter with one substep.
    # Attach the query filter before processing any callbacks.
    params=dict(robot='qbot_forward',goal=goal,goal_radius=stop_radius,spawn=[-1.2,0.,0.],
                nominal='pursuit',filter='none',use_sim_time=True,log_path=str(folder/'nav.csv'))
    ros_args=['--ros-args']
    for k,v in params.items():
        ros_args.extend(['-p',f'{k}:={json.dumps(v) if not isinstance(v,str) else v}'])
    truth=[]
    def observe(msg):
        if 'qbot' in msg.name:
            xy=msg.pose[msg.name.index('qbot')].position
            truth.append((monotonic(),xy.x,xy.y))
    with controller(p) as gate:
        filt=Query(cpu,gate,p,steps,parallel)
        if fast:
            from benchmarks import a14_control_path as control
            filt.cache=control.RowMinimum()
        if bounds:
            from benchmarks.a14_live import Live, build_simd, table, K, verified_centers, lookup, lazy_upper
            if steps!=K or not fast:
                raise ValueError('bounds require --steps 256 --fast')
            libs=build_simd(folder)
            point=table(op,p,v0.dynamics_params,40,K,libs[1])
            if bounds in ('bare','brake','arc'):
                from benchmarks.a14_lower_live import LowerLive, compile_lower
                lower=libs[0] if bounds=='bare' else compile_lower(folder,'halo')
                filt.live=LowerLive((lower,libs[1]),g,op,v0.dynamics_params,point,bounds,p,goal)
            else:
                filt.live=Live(libs,g,op,v0.dynamics_params,point,bounds)
            filt.cache=control.ParallelMinimum()
            plane=np.zeros(op.shape[:2],np.float32)
            lookup(plane,np.zeros(1,dtype='i'),point[1],verified_centers(plane,point[0]))
            lazy_upper(plane,np.zeros(1,dtype='i'),*point)
            for _ in range(3):
                filt.live(gate,plane,np.array([-1.2,0.,0.,.1]),[0.,0.],p.units)
        # Warm the distance kernel and solver with synthetic data before spawning.
        filt.cache.extend(np.full(g.shape[:2],np.inf),filt.xy,np.array([[0.,0.]]),.01,p.footprint_radius)
        decide(cpu,gate,np.zeros(op.shape[:2],np.float32),np.array([-1.2,0.,0.,.1]),[0.,0.],p.units,steps)
        rclpy.init(args=ros_args)
        class TimedNav(FastBrtNav):
            def on_control(self):
                self.begin=monotonic()
                try:
                    return control.tick(self,limit) if fast else super().on_control()
                finally:
                    self.begin=None

            def finish(self,state,message):
                self.why=message
                return super().finish(state,message)

            def publish_rate(self):
                super().publish_rate()
                if getattr(self,'begin',None) is not None and self.state=='driving' and self.queue:
                    publish_ms.append((monotonic()-self.begin)*1000)

        publish_ms=[]
        monitor=rclpy.create_node('local_query_observer')
        proc=node=None
        try:
            end=monotonic()+1.3
            while monotonic()<end:
                rclpy.spin_once(monitor,timeout_sec=.05)
            if len(monitor.get_node_names())!=1:
                raise RuntimeError('ROS domain occupied')
            node=TimedNav()
            assert node.profile.name=='qbot_forward' and node.profile.ctrl_dt==.05
            node.safety=filt
            if fast:
                control.setup(node,align,3.1 if occluded else 1.9)
            node.get_logger().info(f'Attached CPU query local update K={steps} parallel_map={parallel}')
            node.create_subscription(ModelStates,'/model_states',observe,qos_profile_sensor_data)
            args=['ros2','launch','turtlebot3_controls','qbot_launch_world_classic.launch.py',
                  'world:='+str(probe),'gui:=false','x_pose:=-1.2','y_pose:=0.0','yaw_pose:=0.0']
            with (folder/'launch.log').open('x') as log:
                proc=subprocess.Popen(args,stdout=log,stderr=subprocess.STDOUT,start_new_session=True,cwd=folder)
                end=monotonic()+32
                while monotonic()<end and proc.poll() is None and node.state not in ('stopped','reached'):
                    rclpy.spin_once(node,timeout_sec=.05)
                    if node.t0 is not None and node.elapsed()>12:
                        node.finish('stopped','simulation limit')
                if node.state not in ('stopped','reached'):
                    node.finish('stopped','wall limit')
                end=monotonic()+.8
                while monotonic()<end:
                    rclpy.spin_once(node,timeout_sec=.02)
        finally:
            if node is not None:
                node.cmd_pub.publish(Twist())
                node.write_log()
                node.destroy_node()
            if proc is not None and proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid,signal.SIGTERM)
                    proc.wait(timeout=8)
            monitor.destroy_node()
            rclpy.shutdown()
    if not filt.history or len(truth)<10:
        raise RuntimeError('incomplete simulation telemetry')
    xy=np.array(truth)[:,1:]
    np.savetxt(folder/'truth.csv',truth,delimiter=',')
    ms=[r['local_ms'] for r in filt.history]
    summary=dict(bounds=bounds,fast=fast,align=align,limit=limit,occluded=occluded,reason=getattr(node,"why",None),
                 last_result=getattr(node,"last_result",None),stop_radius=stop_radius,publish_ms=publish_ms,parallel=parallel,state=node.state,goal=goal,steps=steps,queries=len(ms),interventions=filt.interventions,
                 sampled_gap=float(np.min(world.distance(xy))-p.footprint_radius),
                 goal_error=float(np.linalg.norm(xy[-1]-goal)),local_ms=np.percentile(ms,[50,99,100]).tolist())
    print({k:v for k,v in summary.items() if k!='publish_ms'},flush=True)
    (folder/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    (folder/'queries.json').write_text(json.dumps(filt.history,indent=2)+'\n')


if __name__=='__main__':
    ap=argparse.ArgumentParser()
    ap.add_argument('--out',type=Path,required=True)
    ap.add_argument('--domain',type=int,required=True)
    ap.add_argument('--goal',type=float,nargs=2,default=[-.7,0.])
    ap.add_argument('--steps',type=int,default=192)
    ap.add_argument('--parallel',action='store_true')
    ap.add_argument('--stop-radius',type=float,default=.2)
    for flag in ("fast","align","occluded"):
        ap.add_argument("--"+flag,action="store_true")
    ap.add_argument("--limit",type=float)
    ap.add_argument('--bounds',choices=['ell','point','lazy','bare','brake','arc'])
    opts=ap.parse_args()
    if not opts.fast and (opts.align or opts.limit is not None or opts.occluded):
        ap.error("align/limit/occluded require --fast")
    run(opts.out,opts.domain,opts.goal,opts.steps,opts.parallel,opts.stop_radius,opts.fast,opts.align,opts.limit,opts.occluded,opts.bounds)
