"""Offline evidence ingestion for controlled colored blocks; no motion commands."""
import argparse, hashlib, json, sqlite3
from pathlib import Path
import cv2
import numpy as np

BANDS = {'green': [(35,100,35,90,255,255)], 'blue': [(90,80,35,135,255,255)], 'red': [(0,100,40,12,255,255),(168,100,40,179,255,255)]}

def detect(path):
    im = cv2.imread(str(path))
    if im is None: raise ValueError('Cannot decode ' + str(path))
    hsv = cv2.cvtColor(im,cv2.COLOR_BGR2HSV); height,width = im.shape[:2]; result = {}
    for color,bands in BANDS.items():
        mask = np.zeros((height,width),np.uint8)
        for a,b,c,d,e,f in bands: mask |= cv2.inRange(hsv,np.array([a,b,c]),np.array([d,e,f]))
        mask = cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
        contours,_ = cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE); candidates = []
        for contour in contours:
            area = float(cv2.contourArea(contour)); x,y,w,h = cv2.boundingRect(contour)
            if not 12 <= area <= width*height*.025 or w<4 or h<4 or y+h/2<height*.59: continue
            if not .4 <= w/float(h) <= 2.2 or area/(w*h)<.45: continue
            clipped = x<=1 or y<=1 or x+w>=width-1 or y+h>=height-1
            quality = 'partial_view' if clipped else ('tiny_candidate_pending_recheck' if area<80 or min(w,h)<8 else 'color_candidate')
            candidates.append({'bbox_xywh':[x,y,w,h],'pixel_area':area,'quality':quality})
        candidates.sort(key=lambda c:c['pixel_area'],reverse=True)
        status = 'not_observed_in_this_frame' if not candidates else ('ambiguous_candidates' if len(candidates)>1 else candidates[0]['quality'])
        result[color] = {'status':status,'candidates':candidates,'object_map_position':None}
        for item in candidates:
            x,y,w,h=item['bbox_xywh']; cv2.rectangle(im,(x,y),(x+w,y+h),(0,200,255),2)
            cv2.putText(im,color+' candidate',(x,max(18,y-6)),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,200,255),1)
    return result,im

def main():
    p=argparse.ArgumentParser();p.add_argument('--run-dir',required=True);p.add_argument('--database',required=True);args=p.parse_args()
    folder=Path(args.run_dir).resolve();session='openfloor_first_20261112'
    initial=json.loads((folder/'preflight.json').read_text(encoding='utf-8'))
    middle=json.loads((folder/'f01'/'observation.json').read_text(encoding='utf-8'))
    final=json.loads((folder/'final_stop.json').read_text(encoding='utf-8'))
    frames=[('start',folder/'start.jpg',initial['image_stamp']),('f01',folder/'f01'/'observation.jpg',middle['image_capture_unix']),('final',folder/'final.jpg',final['image_capture_unix'])]
    db=sqlite3.connect(args.database)
    db.executescript('CREATE TABLE IF NOT EXISTS floor_scene_events(event_id TEXT PRIMARY KEY,session_id TEXT NOT NULL,capture_unix REAL NOT NULL,image_path TEXT NOT NULL,image_sha256 TEXT NOT NULL,metadata_json TEXT NOT NULL); CREATE TABLE IF NOT EXISTS floor_color_evidence(event_id TEXT NOT NULL,color TEXT NOT NULL,status TEXT NOT NULL,detection_json TEXT NOT NULL,PRIMARY KEY(event_id,color));')
    events=[]
    for name,path,stamp in frames:
        colors,im=detect(path); event=session+':'+name; digest=hashlib.sha256(path.read_bytes()).hexdigest()
        annotation=folder/(name+'_annotated.jpg')
        if not cv2.imwrite(str(annotation),im): raise IOError('Cannot write annotation')
        record={'event_id':event,'image_capture_unix':stamp,'image_path':str(path),'colors':colors,'detector_version':'floor_color_candidates_v1','object_positions_available':False,'scope':'Controlled colored floor candidates only; no learned identity; not observed is not negative evidence'}
        (folder/(name+'_detection.json')).write_text(json.dumps(record,ensure_ascii=False,indent=2),encoding='utf-8')
        previous=db.execute('SELECT image_sha256 FROM floor_scene_events WHERE event_id=?',(event,)).fetchone()
        if previous and previous[0]!=digest: raise ValueError('Event ID payload conflict')
        metadata={'robot_map_pose':final['map_base_pose'] if name=='final' else None,'pose_quality':'initial unvalidated SLAM; not object position','camera_to_base_tf_connected':False}
        db.execute('INSERT OR IGNORE INTO floor_scene_events VALUES(?,?,?,?,?,?)',(event,session,stamp,str(path),digest,json.dumps(metadata)))
        for color,evidence in colors.items(): db.execute('INSERT OR IGNORE INTO floor_color_evidence VALUES(?,?,?,?)',(event,color,evidence['status'],json.dumps(evidence)))
        events.append(record)
    db.commit()
    counts={'frames':db.execute('SELECT COUNT(*) FROM floor_scene_events WHERE session_id=?',(session,)).fetchone()[0],'color_evidence_rows':db.execute('SELECT COUNT(*) FROM floor_color_evidence e JOIN floor_scene_events f ON e.event_id=f.event_id WHERE session_id=?',(session,)).fetchone()[0]}
    summary={'session_id':session,'status':'interrupted_low_battery','full_patrol_complete':False,'physical_return_verified':False,'motion_segments':1,'nominal_command_distance_m':.15,'physical_distance_measured':False,'final_stop':final,'events':events,'database_counts':counts,'map_status':'partial map only; not validated for navigation','object_positions_available':False}
    (folder/'result.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(summary,ensure_ascii=False,indent=2))

if __name__=='__main__': main()
