import json,math,numpy as np
import baseline as b
r=b.session();report=[]
for name in ('P1A','P1B'):
 files=sorted(r.glob('goal_*_'+name+'_current_epoch/result.json'));g=json.loads(files[-1].read_text());rows=[json.loads(p.read_text()) for p in sorted((files[-1].parent/'observation').glob('frame_[0-9][0-9][0-9].json'))];ps=np.asarray([v['pose_map'] for v in rows]);ps[:,2]=np.unwrap(ps[:,2]);settled=np.median(ps,axis=0);target=np.array(g['target']);pos=float(np.linalg.norm(settled[:2]-target[:2]));yaw=abs(math.atan2(math.sin(settled[2]-target[2]),math.cos(settled[2]-target[2])))
 report.append({'point':name,'goal':str(files[-1]),'action_reported_residual_m':g['position_error'],'action_reported_yaw_deg':math.degrees(g['yaw_error']),'settled_pose':settled.tolist(),'settled_residual_m':pos,'settled_yaw_deg':math.degrees(yaw),'settled_pose_pp':np.ptp(ps,axis=0).tolist(),'configured_xy_tolerance_m':.10,'configured_yaw_tolerance_deg':10.,'independent_metric_errors':None})
b.save(r/'arrival_precision_before.json',{'points':report,'interpretation':'coarse goal tolerance permits early success; independent physical error unknown; fixed map/odom mismatch must also be addressed'})
print(json.dumps(report))
