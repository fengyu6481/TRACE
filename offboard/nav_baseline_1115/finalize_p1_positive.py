"""Persist supervised P1 positive evidence; never mark navigation accepted."""
import datetime,hashlib,json,math,pathlib,sqlite3,time
import numpy as np
import baseline as b
from trace_autonomy.object_memory import ObjectMemory

r=b.session();meta=json.loads((r/'manifest.json').read_text());folder=r/'observation_points'/'P1'
rows=[json.loads(f.read_text()) for f in sorted(folder.glob('frame_[0-9][0-9][0-9].json'))]
samples=[]
for row in rows:
 red=[d for d in row['detections'] if d['color']=='red']
 if len(red)!=1:continue
 d=red[0];image=pathlib.Path(row['rgb']);raw=image.with_name(image.stem+'_bgr.npy')
 samples.append(dict(**d,stamp=row['stamp'],packet_id=hashlib.sha256(raw.read_bytes()).hexdigest()+':'+str(row['stamp']),photo=str(image),depth_file=row['depth'],rgb_depth_skew=row['rgb_depth_skew'],image_age=row['age_at_capture']))
if len(samples)<5 or len({s['stamp'] for s in samples})!=len(samples):raise RuntimeError('insufficient distinct positive frames')
positions=np.array([s['position'] for s in samples]);center=np.median(positions,axis=0)
if np.max(np.linalg.norm(positions-center,axis=1))>.12:raise RuntimeError('red detections are not spatially consistent')
pointfile=folder.parent/'P1.json';point=json.loads(pointfile.read_text())
med=np.median(np.array([s['bbox'] for s in samples]),axis=0);x,y,w,h=med
roi=dict(x=max(0,int(x)-40),y=max(0,int(y)-30),width=90,height=75,image_size=[320,240],calibrated=False,basis='proposal around positive target samples; clear and occluded references pending')
reference=r.parent/'20261119_172337_laboratory_observation'/'observation_points'/'P1.json'
previous=json.loads(reference.read_text()) if reference.exists() else None
report=dict(recorded_at=datetime.datetime.now(datetime.timezone.utc).isoformat(),kind='observation_calibration_sample',
 map_id=meta['map_id'],session_id=meta['session_id'],observation_point_id='P1',target_id='red_target',
 observation_state='VISIBLE_TARGET',scope='supervised stationary positive calibration, user placed the target; not an autonomous search episode',
 distinct_acquisition_times=len(samples),frames_captured=len(rows),red_accepted_frames=len(samples),
 depth_median_m=float(np.median([s['depth'] for s in samples])),size_median_m=float(np.median([s['size_estimate'] for s in samples])),
 target_position_map_estimate=center.tolist(),position_peak_to_peak_m=np.ptp(positions,axis=0).tolist(),
 target_height_independently_calibrated=False,detector_changed=False,
 robot_pose_map=point['pose'],robot_pose_independently_calibrated=False,navigation_verified=False,visibility_calibrated=False,
 image_roi_proposal=roi,representative_photo=samples[len(samples)//2]['photo'],
 calibration_changes='target raised on a non-red support and placed closer by the user; two factors changed so specific cause is not isolated',
 previous_point_record=str(reference) if previous else None,
 estimated_pose_change_from_previous=[point['pose'][i]-previous['pose'][i] for i in range(3)] if previous else None,
 samples=samples,task_latest_pointer_updated=False)
target=folder/'positive_calibration.json';eventfile=folder/'positive_calibration_event.json'
dbpath=b.BASE.parent/'trace_events.sqlite3'
if eventfile.exists():
 event=json.loads(eventfile.read_text())
else:
 memory=ObjectMemory(dbpath)
 try:event_id=memory.event(meta['map_id'],'observation_calibration_sample',report)
 finally:memory.close()
 event=dict(event_id=event_id,database=str(dbpath),kind='observation_calibration_sample',task_latest_pointer_updated=False)
 b.save(eventfile,event)
report['persistence']=event;b.save(target,report)
point.update(image_roi_proposal=roi,red_positive_sampling_verified=True,red_positive_report=str(target),
 red_detected_frames=len(samples),sampling_status='positive RGBD sampling passed; navigation and visibility calibration pending',
 previous_candidate_record=str(reference) if previous else None,target_configuration='raised red target, approximately 8cm support and 0.8-1.0m ahead as reported by user')
b.save(pointfile,point)
checks=[(f,json.loads(f.read_text())) for f in r.glob('static_check_*.json')]
if checks:
 f,d=max(checks,key=lambda x:x[1]['finished_at']);meta.update(static_check_passed=d['passed'],static_check_file=str(f),static_check_history=[dict(file=str(cf),passed=cd['passed']) for cf,cd in checks])
meta.update(observation_registration_status='P1_positive_capture_verified_visibility_and_navigation_pending',positive_calibration_report=str(target));b.save(r/'manifest.json',meta)
con=sqlite3.connect('file:'+str(dbpath)+'?mode=ro',uri=True)
saved=con.execute('SELECT kind,payload FROM autonomy_events WHERE event_id=?',(event['event_id'],)).fetchone();con.close()
assert saved and saved[0]=='observation_calibration_sample' and json.loads(saved[1])['red_accepted_frames']==len(samples)
print(json.dumps({k:v for k,v in report.items() if k!='samples'}))
