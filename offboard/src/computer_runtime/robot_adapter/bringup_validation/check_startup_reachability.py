#!/usr/bin/env python3
"""Replay the actual startup grid; no ROS publishers or hardware commands."""
import json,pathlib,sys
from types import SimpleNamespace as S
import numpy as np
from trace_autonomy.planning import reachable,frontier_candidates,observation_candidates
root=pathlib.Path('/home/ubuntu/ros2_ws/src/trace');runtime=pathlib.Path((root/'data/active_runtime.txt').read_text().strip())
d=json.loads((runtime/'map_snapshot.json').read_text())
m=S(data=d['data'],info=S(height=d['height'],width=d['width'],resolution=d['res'],origin=S(position=S(x=d['origin'][0],y=d['origin'][1]),orientation=S(x=0,y=0,z=0,w=1))))
p=(.13936,-.05170,.01776)
g,f,dist=reachable(m,p)
result=dict(reachable_cells=int(np.isfinite(dist).sum()),frontiers=len(frontier_candidates(m,p,[])),observations=len(observation_candidates(m,p)))
print(json.dumps(result));assert result['reachable_cells']>20 and result['frontiers']>0 and result['observations']>0,'startup grid traps robot'
