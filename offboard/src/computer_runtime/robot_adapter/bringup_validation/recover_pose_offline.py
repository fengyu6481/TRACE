#!/usr/bin/env python3
"""Match stopped scans to the pre-motion grid; never publishes or arms."""
import numpy as np,json,pathlib,math
from scipy.ndimage import distance_transform_edt,map_coordinates
from scipy.optimize import minimize
r=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/data/offboard_runtime');m=json.loads((r/'recovery/full_map.json').read_text());meta=json.loads((r/'recovery/metadata.json').read_text());arrays=np.load(r/'recovery/scans.npz')['ranges'];g=np.array(m['data']).reshape(m['height'],m['width']);res=m['res'];ox,oy=m['origin'];yy,xx=np.indices(g.shape);wx=ox+(xx+.5)*res;wy=oy+(yy+.5)*res
# User-imposed boundary cells are not observed walls.
inside=np.ones(g.shape,dtype=bool);occupied=(g>50)&inside
if occupied.sum()<20:raise RuntimeError('insufficient physical map features')
distance=distance_transform_edt(~occupied)*res
angles=meta['angle_min']+np.arange(arrays.shape[1])*meta['angle_increment'];rr=np.nanmedian(np.where(np.isfinite(arrays),arrays,np.nan),axis=0);good=np.isfinite(rr)&(rr>.3)&(rr<8.);px=.0959394346777203-rr[good]*np.cos(angles[good]);py=-.0000103974386779226-rr[good]*np.sin(angles[good]);initial=m['pose'];features=[]
def score(p,details=False):
 x=p[0]+np.cos(p[2])*px-np.sin(p[2])*py;y=p[1]+np.sin(p[2])*px+np.cos(p[2])*py
 valid=np.ones(x.shape,dtype=bool)
 if valid.sum()<20:return 10.
 values=map_coordinates(distance,[(y[valid]-oy)/res-.5,(x[valid]-ox)/res-.5],order=1,mode='constant',cval=1.)
 # Keep the same endpoints selected by a wide initial pose mask.
 if details:return dict(points=int(valid.sum()),p50=float(np.median(values)),p90=float(np.percentile(values,90)),mean=float(np.minimum(values,.2).mean()))
 return float(np.minimum(values,.2).mean())
bounds=[(initial[0]-.4,initial[0]+.4),(initial[1]-.4,initial[1]+.4),(initial[2]-.3,initial[2]+.3)]
solutions=[]
for dx,dy in [(0,0),(.1,0),(0,.1),(-.1,0),(0,-.1),(.1,.1)]:
 p=minimize(score,[initial[0]+dx,initial[1]+dy,initial[2]],method='Powell',bounds=bounds,options=dict(xtol=.0005,ftol=.00001));solutions.append(dict(pose=p.x.tolist(),cost=float(p.fun),quality=score(p.x,True)))
solutions.sort(key=lambda a:a['cost']);out=dict(reference='full live map frozen after checked localization fault; possible pre-fault motion distortion',physical_map_cells=int(occupied.sum()),initial=initial,initial_quality=score(initial,True),solutions=solutions);(r/'recovery/scan_map_recovery.json').write_text(json.dumps(out,indent=2));print(json.dumps(out))
