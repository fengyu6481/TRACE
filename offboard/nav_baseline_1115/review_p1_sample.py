"""Offline evidence review, without changing detector or task memory."""
import json,pathlib,time,cv2,numpy as np
import baseline as b
r=b.session();out=r/'observation_points'/'P1';rows=[]
# Proposed image region around the user-designated foreground floor target.
# This is an image-space calibration proposal, not a metric floor boundary.
roi=[110,145,100,70]
for f in sorted(out.glob('frame_[0-9][0-9][0-9].json')):
 d=json.loads(f.read_text());a=np.load(d['depth']);z=a.astype(float)*(.001 if d['depth_encoding']=='16UC1' else 1.)
 candidates=[]
 for c in d['red_candidates']:
  x,y,w,h=c['bbox'];area=c['pixels']
  if x>=roi[0] and y>=roi[1] and x+w<=roi[0]+roi[2] and y+h<=roi[1]+roi[3]:
   shape=area>=35 and min(w,h)>=5 and area/(w*h)>=.4 and .35<w/h<2.8
   candidates.append(dict(**c,shape_gate_passed=shape,depth_gate_passed=c['valid_depth_pixels']>=12))
 rows.append(dict(frame=f.name,candidates=candidates,near_depth_pixels=int(np.count_nonzero((z>.3)&(z<2.5)))))
report=dict(at=time.time(),frames=len(rows),image_roi_proposal=dict(x=roi[0],y=roi[1],width=roi[2],height=roi[3],image_size=[320,240],calibrated=False),
 roi_red_candidate_frames=sum(bool(x['candidates']) for x in rows),detector_accepted_frames=sum(bool(json.loads(f.read_text())['detections']) for f in sorted(out.glob('frame_[0-9][0-9][0-9].json'))),
 frames_with_near_depth=sum(x['near_depth_pixels']>0 for x in rows),rows=rows,
 conclusion='Foreground red candidate visible in RGB; RGB-D detector has insufficient depth. This remains calibration evidence, not autonomous confirmation.',
 observation_state='UNOBSERVABLE',visibility_calibrated=False)
b.save(out/'sample_review.json',report)
im=cv2.imread(str(out/'frame_007.jpg'));x,y,w,h=roi
cv2.rectangle(im,(x,y),(x+w,y+h),(0,220,255),1)
cv2.putText(im,'P1 ROI proposal',(x,y-5),cv2.FONT_HERSHEY_SIMPLEX,.35,(0,220,255),1)
for c in rows[len(rows)//2]['candidates']:
 x,y,w,h=c['bbox'];cv2.rectangle(im,(x-2,y-2),(x+w+2,y+h+2),(0,255,0),1)
cv2.imwrite(str(out/'P1_review.jpg'),cv2.resize(im,(640,480)))
point_path=out.parent/'P1.json';point=json.loads(point_path.read_text());point['image_roi_proposal']=report['image_roi_proposal'];point['sampling_status']='RGB target candidate captured; depth invalid; calibration pending';point['review_report']=str(out/'sample_review.json');b.save(point_path,point)
print(json.dumps({k:v for k,v in report.items() if k!='rows'}))
