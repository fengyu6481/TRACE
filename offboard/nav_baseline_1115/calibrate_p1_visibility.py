"""Install a computer-side visibility candidate and freeze P1 calibration, without motor control."""
import hashlib,json,pathlib,time,collections
import cv2,numpy as np
import baseline as b
from trace_autonomy.object_memory import ObjectMemory

MODULE='''"""Conservative fixed-view RGBD reference assessment; independent validation required."""
import math,cv2,numpy as np

def assess_visibility(bgr,depth,detections,reference_rgb,reference_depth,stable_mask,config,*,map_id,pose,image_age,rgb_depth_skew):
 def unknown(reason,metrics=None):return dict(state='UNOBSERVABLE',reason=reason,metrics=metrics or {})
 if map_id!=config['map_id']:return unknown('map_mismatch')
 expected=tuple(config['image_size'][::-1])
 if bgr is None or bgr.shape!=expected+(3,) or depth.shape!=expected or reference_rgb.shape!=bgr.shape or reference_depth.shape!=expected or stable_mask.shape!=expected:return unknown('geometry_mismatch')
 if not math.isfinite(image_age) or not 0<=image_age<=config['maximum_image_age_s'] or not math.isfinite(rgb_depth_skew) or abs(rgb_depth_skew)>config['maximum_rgb_depth_skew_s']:return unknown('stale_or_unsynchronized_image')
 pose=np.asarray(pose,float);anchor=np.asarray(config['pose_map'],float)
 if pose.shape!=(3,) or not np.isfinite(pose).all():return unknown('pose_invalid')
 yaw=math.atan2(math.sin(pose[2]-anchor[2]),math.cos(pose[2]-anchor[2]))
 if np.linalg.norm(pose[:2]-anchor[:2])>config['maximum_pose_translation_m'] or abs(yaw)>config['maximum_pose_yaw_rad']:return unknown('view_pose_outside_calibration')
 x,y,w,h=config['roi'];cx,cy,cw,ch=config['target_neighborhood']
 region=np.zeros(expected,bool);region[y:y+h,x:x+w]=True;mask=stable_mask.astype(bool)&region
 if mask.sum()<config['minimum_reference_depth_pixels']:return unknown('reference_depth_insufficient')
 valid=np.isfinite(depth)&(depth>.3)&(depth<2.5)
 delta=np.mean(np.abs(bgr.astype(float)-reference_rgb.astype(float)),axis=2)
 rgb=float(np.mean(delta[mask]<config['rgb_pixel_difference']))
 dep=float(np.count_nonzero(mask&valid&(np.abs(depth-reference_depth)<config['depth_agreement_m']))/mask.sum())
 core=depth[cy:cy+ch,cx:cx+cw];near=np.isfinite(core)&(core>.3)&(core<config['target_depth_m']-config['foreground_margin_m'])
 foreground=float(np.mean(near))
 metrics=dict(reference_rgb_agreement=rgb,reference_depth_agreement=dep,foreground_fraction=foreground,reference_depth_pixels=int(mask.sum()))
 if foreground>config['maximum_foreground_fraction']:return unknown('closer_surface_blocks_target_region',metrics)
 if rgb<config['minimum_rgb_agreement'] or dep<config['minimum_depth_agreement']:return unknown('reference_view_not_confirmed',metrics)
 reds=[]
 for d in detections:
  if d.get('color')!='red':continue
  bx,by,bw,bh=d['bbox'];u,v=bx+bw/2,by+bh/2
  if cx<=u<cx+cw and cy<=v<cy+ch:reds.append(d)
 if len(reds)==1:return dict(state='VISIBLE_TARGET',reason='new_red_detection_in_confirmed_reference_view',metrics=metrics,detection=reds[0])
 if len(reds)>1:return unknown('ambiguous_red_detections',metrics)
 hsv=cv2.cvtColor(bgr[cy:cy+ch,cx:cx+cw],cv2.COLOR_BGR2HSV)
 red=cv2.inRange(hsv,(0,100,35),(12,255,255))|cv2.inRange(hsv,(168,100,35),(179,255,255))
 count,_,stats,_=cv2.connectedComponentsWithStats(red)
 if any(s[cv2.CC_STAT_AREA]>=config['unresolved_red_component_pixels'] for s in stats[1:]):return unknown('red_candidate_has_no_valid_target_measurement',metrics)
 return dict(state='CLEAR_NO_TARGET',reason='reference_view_and_depth_confirmed_without_red_candidate',metrics=metrics)
'''

r=b.session();meta=json.loads((r/'manifest.json').read_text());p=r/'observation_points'/'P1'
module=b.ROOT/'trace_autonomy/trace_autonomy/observation_visibility.py'
if module.exists() and module.read_text()!=MODULE:raise RuntimeError('existing module differs; inspect before replacement')
module.write_text(MODULE)
from trace_autonomy.observation_visibility import assess_visibility
clear=json.loads((p/'clear_reference/clear_reference_report.json').read_text());positive=json.loads((p/'positive_calibration.json').read_text());point=json.loads((p.parent/'P1.json').read_text())
configfile=p/'visibility_candidate.json'
if configfile.exists():config=json.loads(configfile.read_text())
else:
 config=dict(version='P1_fixed_view_candidate_v1',frozen_at=time.time(),map_id=meta['map_id'],observation_point_id='P1',pose_map=point['pose'],image_size=[320,240],
  roi=[clear['image_roi_proposal'][k] for k in ('x','y','width','height')],target_neighborhood=[clear['target_neighborhood_proposal'][k] for k in ('x','y','width','height')],
  maximum_image_age_s=.5,maximum_rgb_depth_skew_s=.05,maximum_pose_translation_m=.03,maximum_pose_yaw_rad=.035,
  minimum_reference_depth_pixels=200,rgb_pixel_difference=30.,depth_agreement_m=.08,minimum_rgb_agreement=.90,minimum_depth_agreement=.90,
  target_depth_m=positive['depth_median_m'],foreground_margin_m=.08,maximum_foreground_fraction=.10,unresolved_red_component_pixels=8,
  threshold_basis='conservative candidate within separation observed on labelled development scenes; unchanged original red detector; freeze before new capture',
  scope='same map, fixed P1 view and support; not general visibility or navigation acceptance',reference_rgb=clear['reference_rgb'],reference_geometry=clear['reference_depth'],
  implementation_sha256=hashlib.sha256(MODULE.encode()).hexdigest(),independent_validation_passed=False,navigation_verified=False)
 b.save(configfile,config)
ref=cv2.imread(config['reference_rgb']);geom=np.load(config['reference_geometry']);rd=geom['depth_median'];mask=geom['stable_valid_depth_mask']
results=[]
for label,expected in [('positive','VISIBLE_TARGET'),('clear_reference','CLEAR_NO_TARGET'),('occluded_reference','UNOBSERVABLE')]:
 folder=p if label=='positive' else p/label
 frames=[]
 for f in sorted(folder.glob('frame_[0-9][0-9][0-9].json')):
  row=json.loads(f.read_text());im=np.load(f.with_name(f.stem+'_bgr.npy'));dep=np.load(row['depth']).astype(float)*(.001 if row['depth_encoding']=='16UC1' else 1.)
  result=assess_visibility(im,dep,row['detections'],ref,rd,mask,config,map_id=meta['map_id'],pose=row['pose_map'],image_age=row['age_at_capture'],rgb_depth_skew=row['rgb_depth_skew'])
  frames.append(dict(frame=str(f),stamp=row['stamp'],expected=expected,**result))
 results.append(dict(scene=label,expected=expected,frames=len(frames),counts=dict(collections.Counter(x['state'] for x in frames)),all_match=bool(frames) and all(x['state']==expected for x in frames)))
 b.save(folder/'visibility_candidate_development.json',dict(scope='development replay, used for calibration, not independent validation',frames=frames))
 if label=='occluded_reference':
  report=dict(kind='visibility_calibration_reference',at=time.time(),map_id=meta['map_id'],observation_point_id='P1',supervised_ground_truth='UNOBSERVABLE',
   label_basis='user reports target restored behind screen; captured image shows screen covering support and target region',
   frames=len(frames),red_accepted_frames=sum(bool(json.loads(f.read_text())['detections']) for f in []),
   candidate_counts=dict(collections.Counter(x['state'] for x in frames)),representative_photo=str(folder/'native_camera.jpg'),
   operational_validation_passed=False,task_latest_pointer_updated=False,configuration=str(configfile))
  report['red_accepted_frames']=sum(any(d['color']=='red' for d in json.loads(f.read_text())['detections']) for f in sorted(folder.glob('frame_[0-9][0-9][0-9].json')))
  eventfile=folder/'occlusion_reference_event.json'
  if not eventfile.exists():
   mem=ObjectMemory(b.BASE.parent/'trace_events.sqlite3')
   try:key=mem.event(meta['map_id'],'visibility_calibration_reference',report)
   finally:mem.close()
   b.save(eventfile,dict(event_id=key))
  b.save(folder/'occlusion_reference_report.json',report)
report=dict(at=time.time(),config=str(configfile),implementation=str(module),development_results=results,development_all_match=all(x['all_match'] for x in results),independent_validation_passed=False,navigation_verified=False)
b.save(p/'visibility_development_report.json',report)
point.update(occlusion_reference_report=str(p/'occluded_reference/occlusion_reference_report.json'),visibility_candidate_config=str(configfile),visibility_calibration_status='three labelled development scenes captured; rules frozen; fresh validation pending',visibility_calibrated=False)
b.save(p.parent/'P1.json',point);meta.update(calibration_next_stage='fresh occluded validation with frozen rules, then independent clear and positive validation');b.save(r/'manifest.json',meta)
if not report['development_all_match']:raise RuntimeError('development cases disagree; do not claim ready')
print(json.dumps(report))
