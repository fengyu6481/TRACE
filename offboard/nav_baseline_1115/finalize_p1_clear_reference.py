"""Register independently labelled empty P1 references, without asserting visibility validation."""
import datetime,hashlib,json,pathlib,sqlite3,time
import cv2,numpy as np
import baseline as b
from trace_autonomy.object_memory import ObjectMemory

r=b.session();meta=json.loads((r/'manifest.json').read_text());p=r/'observation_points'/'P1';out=p/'clear_reference'
point=json.loads((p.parent/'P1.json').read_text());positive=json.loads((p/'positive_calibration.json').read_text())
files=sorted(out.glob('frame_[0-9][0-9][0-9].json'));rows=[json.loads(f.read_text()) for f in files]
if len(rows)<5 or len({x['stamp'] for x in rows})!=len(rows):raise RuntimeError('insufficient distinct frames')
if any(any(d['color']=='red' for d in row['detections']) for row in rows):raise RuntimeError('red detection in clear reference; inspect manually')
pose=np.array([x['pose_map'] for x in rows]);pose[:,2]=np.unwrap(pose[:,2]);pp=np.ptp(pose,axis=0)
if pp[0]>.02 or pp[1]>.02 or pp[2]>np.deg2rad(2):raise RuntimeError('reference acquisition pose unstable')
roi=point['image_roi_proposal'];x,y,w,h=[roi[k] for k in ('x','y','width','height')]
images=np.array([np.load(f.with_name(f.stem+'_bgr.npy')) for f in files]);depths=np.array([np.load(row['depth']).astype(float)*(.001 if row['depth_encoding']=='16UC1' else 1.) for row in rows])
template=np.median(images,axis=0).astype(np.uint8);valid=np.isfinite(depths)&(depths>.3)&(depths<2.5)
coverage=valid.mean(axis=0);masked=np.ma.array(depths,mask=~valid);reference_depth=np.ma.median(masked,axis=0).filled(np.nan).astype(np.float32)
depthmask=coverage>=.8;cv2.imwrite(str(out/'rgb_median_reference.png'),template)
np.savez_compressed(out/'reference_geometry.npz',depth_median=reference_depth,depth_valid_fraction=coverage,stable_valid_depth_mask=depthmask)
depthcounts=valid[:,y:y+h,x:x+w].sum(axis=(1,2));targetboxes=np.array([s['bbox'] for s in positive['samples']]);tx,ty,tw,th=np.median(targetboxes,axis=0).astype(int)
cx,cy=int(max(0,tx-8)),int(max(0,ty-8));cw,ch=int(min(320-cx,tw+16)),int(min(240-cy,th+16))
annotated=template.copy();cv2.rectangle(annotated,(x,y),(x+w,y+h),(0,220,255),1);cv2.rectangle(annotated,(cx,cy),(cx+cw,cy+ch),(255,180,0),1)
cv2.imwrite(str(out/'clear_reference_review.png'),cv2.resize(annotated,(640,480)))
refs=[dict(frame=str(f),stamp=row['stamp'],photo=row['rgb'],depth=row['depth'],lossless_rgb_sha256=hashlib.sha256(f.with_name(f.stem+'_bgr.npy').read_bytes()).hexdigest()) for f,row in zip(files,rows)]
report=dict(kind='visibility_calibration_reference',recorded_at=datetime.datetime.now(datetime.timezone.utc).isoformat(),map_id=meta['map_id'],session_id=meta['session_id'],observation_point_id='P1',
 supervised_ground_truth='CLEAR_NO_TARGET',human_confirmation='user reports red target removed, non-red support retained, car not moved, region unobstructed',
 label_basis=['explicit user physical setup confirmation','visual inspection of captured native scene','original detector accepted no red targets'],
 operational_state='UNOBSERVABLE',operational_state_reason='visibility decision rules not yet validated against occlusion; supervised label is calibration ground truth only',
 distinct_frames=len(rows),red_accepted_frames=0,pose_peak_to_peak=pp.tolist(),image_roi_proposal=roi,target_neighborhood_proposal=dict(x=cx,y=cy,width=cw,height=ch),
 near_depth_pixels_in_roi_range=[int(depthcounts.min()),int(depthcounts.max())],stable_valid_near_depth_pixels_in_roi=int(depthmask[y:y+h,x:x+w].sum()),
 reference_rgb=str(out/'rgb_median_reference.png'),reference_depth=str(out/'reference_geometry.npz'),reference_review=str(out/'clear_reference_review.png'),
 references=refs,visibility_calibrated=False,navigation_verified=False,task_latest_pointer_updated=False,
 pending=['occluded-region reference','independent clear and occluded validation samples','arrival view verification'])
eventfile=out/'reference_event.json';dbpath=b.BASE.parent/'trace_events.sqlite3'
if eventfile.exists():event=json.loads(eventfile.read_text())
else:
 mem=ObjectMemory(dbpath)
 try:event_id=mem.event(meta['map_id'],'visibility_calibration_reference',report)
 finally:mem.close()
 event=dict(event_id=event_id,database=str(dbpath));b.save(eventfile,event)
report['persistence']=event;b.save(out/'clear_reference_report.json',report)
point.update(clear_reference_report=str(out/'clear_reference_report.json'),visibility_calibration_status='positive and supervised clear references captured; occlusion validation pending',visibility_calibrated=False)
b.save(p.parent/'P1.json',point)
meta.update(observation_registration_status='P1_positive_and_clear_references_captured_occlusion_pending',calibration_next_stage='supervised occluded-region reference capture, no navigation');b.save(r/'manifest.json',meta)
db=sqlite3.connect('file:'+str(dbpath)+'?mode=ro',uri=True);saved=db.execute('SELECT payload FROM autonomy_events WHERE event_id=?',(event['event_id'],)).fetchone();db.close()
assert saved and json.loads(saved[0])['distinct_frames']==len(rows)
print(json.dumps({k:v for k,v in report.items() if k!='references'}))
