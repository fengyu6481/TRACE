"""Replay fresh P1 images through frozen computer-side rules; no motion."""
import argparse,collections,hashlib,json,pathlib,time
import cv2,numpy as np
import baseline as b
from trace_autonomy.observation_visibility import assess_visibility
from trace_autonomy.object_memory import ObjectMemory

a=argparse.ArgumentParser();a.add_argument('--sample-label',required=True);a.add_argument('--expected',required=True,choices=['VISIBLE_TARGET','CLEAR_NO_TARGET','UNOBSERVABLE']);args=a.parse_args()
if not all(c.isalnum() or c in '_-' for c in args.sample_label):raise ValueError('invalid label')
r=b.session();meta=json.loads((r/'manifest.json').read_text());p=r/'observation_points'/'P1';folder=p/args.sample_label
config_path=p/'visibility_candidate.json';cfg=json.loads(config_path.read_text());ref=cv2.imread(cfg['reference_rgb']);geo=np.load(cfg['reference_geometry'])
module=b.ROOT/'trace_autonomy/trace_autonomy/observation_visibility.py'
if hashlib.sha256(module.read_bytes()).hexdigest()!=cfg['implementation_sha256']:raise RuntimeError('implementation changed since freeze')
files=sorted(folder.glob('frame_[0-9][0-9][0-9].json'));frames=[];last=None
for f in files:
 row=json.loads(f.read_text())
 if row['received_at']<=cfg['frozen_at']:raise RuntimeError('sample predates rule freeze')
 im=np.load(f.with_name(f.stem+'_bgr.npy'));dep=np.load(row['depth']).astype(float)*(.001 if row['depth_encoding']=='16UC1' else 1.)
 kwargs=dict(map_id=meta['map_id'],pose=row['pose_map'],image_age=row['age_at_capture'],rgb_depth_skew=row['rgb_depth_skew'])
 result=assess_visibility(im,dep,row['detections'],ref,geo['depth_median'],geo['stable_valid_depth_mask'],cfg,**kwargs)
 frames.append(dict(frame=str(f),stamp=row['stamp'],**result));last=(row,im,dep,kwargs)
if len(frames)<5:raise RuntimeError('too few fresh validation frames')
row,im,dep,kwargs=last;fault_checks={}
for name,changes in [('wrong_map',dict(map_id='unmatched')),('stale_image',dict(image_age=1.)),('unsynchronized',dict(rgb_depth_skew=.2)),('wrong_pose',dict(pose=[row['pose_map'][0]+.2,*row['pose_map'][1:]]))]:
 result=assess_visibility(im,dep,row['detections'],ref,geo['depth_median'],geo['stable_valid_depth_mask'],cfg,**dict(kwargs,**changes));fault_checks[name]=result['state']=='UNOBSERVABLE'
result=assess_visibility(im,np.zeros_like(dep),[],ref,geo['depth_median'],geo['stable_valid_depth_mask'],cfg,**kwargs);fault_checks['missing_depth']=result['state']=='UNOBSERVABLE'
counts=dict(collections.Counter(x['state'] for x in frames));passed=all(x['state']==args.expected for x in frames) and all(fault_checks.values())
report=dict(at=time.time(),map_id=meta['map_id'],point_id='P1',sample_label=args.sample_label,expected=args.expected,frames=len(frames),counts=counts,passed=passed,
 validation_scope='new acquisition times after rule freeze, same physical placement; no independent scene rearrangement or navigation',
 config=str(config_path),config_sha256=hashlib.sha256(config_path.read_bytes()).hexdigest(),implementation_sha256=cfg['implementation_sha256'],fault_checks=fault_checks,results=frames,
 visibility_acceptance_complete=False,navigation_verified=False,task_latest_pointer_updated=False)
reportfile=folder/'visibility_validation.json';eventfile=folder/'visibility_validation_event.json'
if not eventfile.exists():
 memory=ObjectMemory(b.BASE.parent/'trace_events.sqlite3')
 try:key=memory.event(meta['map_id'],'visibility_candidate_validation',report)
 finally:memory.close()
 b.save(eventfile,dict(event_id=key))
b.save(reportfile,report)
pointfile=p.parent/'P1.json';point=json.loads(pointfile.read_text());validations=point.setdefault('visibility_candidate_validations',{});validations[args.sample_label]=dict(report=str(reportfile),expected=args.expected,passed=passed,frames=len(frames));point['visibility_calibrated']=False;b.save(pointfile,point)
print(json.dumps({k:v for k,v in report.items() if k!='results'}))
if not passed:raise RuntimeError('visibility validation failed; preserve candidate status')
