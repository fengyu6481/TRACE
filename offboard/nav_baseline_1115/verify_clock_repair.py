"""Regression: old low RTT expires; drift updates; backward OS steps cannot reverse ROS time."""
from collections import deque
from types import SimpleNamespace
from unittest.mock import patch
import json
from trace_autonomy.offboard_bridge import Bridge
import baseline
x=SimpleNamespace(role='computer',clock_samples=deque(),clock_epoch=None,clock_target=None,clock_last_mono=None,clock_sync_mono=0.,clock_last_output=None,clock_offset=None,clock_rtt=float('inf'))
clock={'mono':1.,'wall':1001.}
with patch('trace_autonomy.offboard_bridge.time.monotonic',lambda:clock['mono']),patch('trace_autonomy.offboard_bridge.time.time',lambda:clock['wall']):
 def pong(rtt,offset):
  t3=clock['wall'];t0=t3-rtt
  Bridge.on_packet(x,{'kind':'pong','t0':t0,'t1':t0+rtt/2+offset,'t2':t0+rtt/2+offset},b'')
 pong(.002,-.16);first=Bridge.robot_time(x)
 clock.update(mono=13.,wall=1013.);pong(.02,0.)
 assert abs(x.clock_offset)<1e-6 and len(x.clock_samples)==1,'lifetime-minimum stale sample retained'
 second=Bridge.robot_time(x);assert second>=first
 clock.update(mono=14.,wall=1014.);third=Bridge.robot_time(x)
 assert third>second and abs(third-1014.)<.04,'slew did not catch modest drift'
 # Model an OS backward wall adjustment after the good low-latency sample ages out.
 clock.update(mono=25.,wall=1024.);pong(.02,0.);previous=Bridge.robot_time(x)
 values=[]
 for i in range(1,201):
  clock['mono']=25+i*.01;clock['wall']=1024+i*.01
  values.append(Bridge.robot_time(x))
 assert all(b>=a for a,b in zip([previous]+values,values)),'clock regressed'
result={'passed':True,'expired_stale_minimum_rtt':True,'drift_updates':True,'backward_wall_step_monotonic':True,'simulation_only':True}
baseline.save(baseline.session()/'clock_repair_regression.json',result);print(json.dumps(result))
