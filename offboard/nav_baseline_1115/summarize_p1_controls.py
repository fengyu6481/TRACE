"""Summarize saved stationary calibration controls; no hardware operations."""
import json,time,numpy as np
import baseline as b
r=b.session();p=r/'observation_points'/'P1';controls={}
for label in ('original','white_paper_control','upright_paper_control'):
 folder=p if label=='original' else p/label;rows=[]
 for f in sorted(folder.glob('frame_[0-9][0-9][0-9].json')):
  d=json.loads(f.read_text());z=np.load(d['depth']).astype(float)*(.001 if d['depth_encoding']=='16UC1' else 1.)
  near=z[(z>.3)&(z<2.5)]
  rows.append(dict(frame=f.name,near_pixels=len(near),near_depth_median=float(np.median(near)) if len(near) else None,red_accepted=any(x['color']=='red' for x in d['detections'])))
 controls[label]=dict(frames=len(rows),frames_with_near_depth=sum(x['near_pixels']>0 for x in rows),red_accepted_frames=sum(x['red_accepted'] for x in rows),rows=rows)
report=dict(at=time.time(),map_id=json.loads((r/'manifest.json').read_text())['map_id'],controls=controls,
 finding='Upright white reference restores near depth around 1.4m; flat white reference and foreground red block had no near depth. Near-range camera operation demonstrated, floor target measurement remains invalid. Specific physical cause not established.',
 detector_changed=False,no_motion_commands=True)
b.save(p/'depth_control_comparison.json',report)
checks=[(f,json.loads(f.read_text())) for f in r.glob('static_check_*.json')]
f,d=max(checks,key=lambda x:x[1]['finished_at'])
meta=json.loads((r/'manifest.json').read_text());meta.update(static_check_passed=d['passed'],static_check_file=str(f),static_check_scope='stationary pose/timing/map fit only; no independent position calibration or motion qualification',observation_registration_status='P1_candidate_RGBD_target_calibration_pending')
b.save(r/'manifest.json',meta)
print(json.dumps({k:{a:v for a,v in s.items() if a!='rows'} for k,s in controls.items()}))
