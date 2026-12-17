"""Ingest one supervised search into auditable, color-specific event memory. No motion."""
import argparse,cv2,hashlib,json,sqlite3,time
from pathlib import Path
import numpy as np

BANDS={'green':[(35,80,30,88,255,255)],'blue':[(90,80,30,125,255,255)],'red':[(0,100,35,12,255,255),(168,100,35,179,255,255)]}
VERSION='floor_color_v3_controlled_scene'
def detect(path):
 im=cv2.imread(str(path))
 if im is None:raise ValueError('Unreadable '+str(path))
 hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV);out={}
 for color,bands in BANDS.items():
  mask=np.zeros(hsv.shape[:2],np.uint8)
  for a,b,c,d,e,f in bands:mask|=cv2.inRange(hsv,np.array([a,b,c]),np.array([d,e,f]))
  mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
  cs,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE);items=[]
  for contour in cs:
   area=float(cv2.contourArea(contour));x,y,w,h=cv2.boundingRect(contour)
   if not 18<=area<3000 or y+h/2<300 or min(w,h)<4 or not .5<w/float(h)<1.8 or area/(w*h)<=.5:continue
   quality='partial_view' if x<=1 or x+w>=im.shape[1]-1 or y+h>=im.shape[0]-1 else ('complete_color_evidence' if area>=80 and min(w,h)>=8 else 'tiny_pending_recheck')
   items.append({'bbox_xywh':[x,y,w,h],'pixel_area':area,'quality':quality})
  items.sort(key=lambda x:x['pixel_area'],reverse=True)
  out[color]={'status':('not_observed_no_negative_evidence' if not items else 'ambiguous' if len(items)>1 else items[0]['quality']),'candidates':items,'object_map_position':None}
 return out

def main():
 p=argparse.ArgumentParser();p.add_argument('--run-dir',required=True);p.add_argument('--database',required=True);a=p.parse_args()
 folder=Path(a.run_dir).resolve();session=folder.name
 pre=json.loads((folder/'preflight.json').read_text());final=json.loads((folder/'final_stop.json').read_text())
 frames=[('start',folder/'start.jpg',pre['image_capture_unix'],'stationary_start',None)]
 motions=[]
 for path in sorted(folder.glob('*/observation.json')):
  meta=json.loads(path.read_text());name=path.parent.name
  frames.append((name,path.with_suffix('.jpg'),meta['image_capture_unix'],'stationary_after_segment',None))
  summary=json.loads((path.parent/'summary.json').read_text());motions.append(dict(event=name,**summary))
 for path in sorted(folder.glob('*/sweep_*.json')):
  meta=json.loads(path.read_text());frames.append((path.parent.name+'/'+path.stem,path.with_suffix('.jpg'),meta['image_capture_unix'],'moving',meta.get('robot_map_pose')))
 for path in sorted(folder.glob('final_*.json')):
  if path.stem=='final_stop':continue
  meta=json.loads(path.read_text());frames.append((path.stem,path.with_suffix('.jpg'),meta['image_capture_unix'],'stationary_final',meta.get('robot_map_pose')))
 frames.sort(key=lambda x:x[2]);db=sqlite3.connect(a.database);db.execute('PRAGMA foreign_keys=ON')
 db.executescript('''CREATE TABLE IF NOT EXISTS color_search_sessions(session_id TEXT PRIMARY KEY,result_json TEXT NOT NULL);
 CREATE TABLE IF NOT EXISTS color_search_frames(event_id TEXT PRIMARY KEY,session_id TEXT NOT NULL,capture_unix REAL NOT NULL,image_path TEXT NOT NULL,image_sha256 TEXT NOT NULL,metadata_json TEXT NOT NULL);
 CREATE TABLE IF NOT EXISTS color_search_evidence(event_id TEXT NOT NULL,color TEXT NOT NULL,status TEXT NOT NULL,evidence_json TEXT NOT NULL,PRIMARY KEY(event_id,color),FOREIGN KEY(event_id) REFERENCES color_search_frames(event_id));
 CREATE TABLE IF NOT EXISTS color_search_memory(session_id TEXT NOT NULL,object_id TEXT NOT NULL,color TEXT NOT NULL,event_id TEXT NOT NULL,memory_json TEXT NOT NULL,PRIMARY KEY(session_id,object_id),FOREIGN KEY(event_id) REFERENCES color_search_frames(event_id));
 CREATE TABLE IF NOT EXISTS color_search_queries(query_id TEXT PRIMARY KEY,session_id TEXT NOT NULL,query_unix REAL NOT NULL,result_json TEXT NOT NULL);''')
 evidence={color:[] for color in BANDS};events=[]
 for name,path,stamp,mode,pose in frames:
  event=session+':'+name;digest=hashlib.sha256(path.read_bytes()).hexdigest();previous=db.execute('SELECT image_sha256 FROM color_search_frames WHERE event_id=?',(event,)).fetchone()
  if previous and previous[0]!=digest:raise ValueError('Conflicting event '+event)
  colors=detect(path);meta={'viewpoint_id':name,'sampling_mode':mode,'robot_map_pose':pose,'pose_quality':'provisional_SLAM_unvalidated','object_map_position':None,'detector_version':VERSION}
  db.execute('INSERT OR IGNORE INTO color_search_frames VALUES(?,?,?,?,?,?)',(event,session,stamp,str(path),digest,json.dumps(meta)))
  for color,record in colors.items():
   db.execute('INSERT OR IGNORE INTO color_search_evidence VALUES(?,?,?,?)',(event,color,record['status'],json.dumps(record)))
   if record['status']=='complete_color_evidence':evidence[color].append({'event_id':event,'capture_unix':stamp,'image_path':str(path),'sampling_mode':mode,'candidate':record['candidates'][0],'robot_map_pose':pose})
  events.append({'event_id':event,'capture_unix':stamp,'sampling_mode':mode,'colors':colors})
 objects=[]
 for color,items in evidence.items():
  stationary=[x for x in items if x['sampling_mode']!='moving'];unique_stamps=set(x['capture_unix'] for x in items)
  if not stationary or len(unique_stamps)<2:continue
  best=max(stationary,key=lambda x:x['candidate']['pixel_area'])
  memory={'object_id':session+':'+color+'_block','color':color,'state':'observed_color_under_single_block_per_color_assumption','identity_scope':'one distinct block per color, per-session only; not learned instance identity','selected_evidence':best,'complete_evidence_frames':len(items),'independent_timestamps':len(unique_stamps),'last_observed_unix':max(x['capture_unix'] for x in items),'object_map_position':None,'location_semantics':'named camera observation viewpoint, not measured object coordinates','query_semantics':'historical memory; a later find request must acquire fresh evidence'}
  db.execute('INSERT OR IGNORE INTO color_search_memory VALUES(?,?,?,?,?)',(session,memory['object_id'],color,best['event_id'],json.dumps(memory)))
  objects.append(memory)
  im=cv2.imread(best['image_path']);x,y,w,h=best['candidate']['bbox_xywh'];cv2.rectangle(im,(x-3,y-3),(x+w+3,y+h+3),(0,220,255),2);cv2.putText(im,color+' block evidence',(12,25),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,170,255),2);cv2.imwrite(str(folder/(color+'_memory.jpg')),im)
 db.commit();db.close()
 # Reopen a separate connection: prove retrieval from persisted data.
 db=sqlite3.connect(a.database)
 retrieved=[json.loads(x[0]) for x in db.execute('SELECT memory_json FROM color_search_memory WHERE session_id=? ORDER BY color',(session,))]
 counts={'frames':db.execute('SELECT COUNT(*) FROM color_search_frames WHERE session_id=?',(session,)).fetchone()[0],'evidence_rows':db.execute('SELECT COUNT(*) FROM color_search_evidence e JOIN color_search_frames f ON e.event_id=f.event_id WHERE session_id=?',(session,)).fetchone()[0],'objects':len(retrieved)}
 assert counts['frames']==len(frames) and counts['evidence_rows']==len(frames)*3
 assert not db.execute('PRAGMA foreign_key_check').fetchall()
 integrity=db.execute('PRAGMA integrity_check').fetchone()[0];assert integrity=='ok'
 query={'query_id':session+':first_memory_readback','query_unix':time.time(),'state':'historical_evidence_retrieved','objects':retrieved}
 assert query['query_unix']>max(x[2] for x in frames)
 db.execute('INSERT OR IGNORE INTO color_search_queries VALUES(?,?,?,?)',(query['query_id'],session,query['query_unix'],json.dumps(query)))
 all_stops=all(x['controller_zero_state_confirmed'] and x['stop_reason']=='pulse_budget_complete' for x in motions)
 result={'session_id':session,'status':'first_search_memory_complete' if len(retrieved)==3 and all_stops and final['controller_zero_state_confirmed'] else 'partial','backend':'host_ROS1_Melodic','autonomy':'assistant_selected_supervised_waypoints; not autonomous frontier exploration or Nav2','counts':counts,'motion_segments':len(motions),'nominal_translation_m':sum(x['nominal_command_distance_m'] for x in motions),'physical_distance_measured':False,'return_to_start_verified':False,'all_segment_stops_verified':all_stops,'initial_battery_mv':pre['battery_mv'],'final_battery_mv':final['battery_mv'],'objects':retrieved,'map_status':'provisional_gmapping_saved_not_navigation_validated','object_map_positions_available':False,'database_integrity':integrity,'query_id':query['query_id'],'onsite_confirmation':'User confirmed fully stopped and no collisions throughout','camera_base_tf':'not calibrated or connected; no metric object coordinates'}
 db.execute('INSERT OR IGNORE INTO color_search_sessions VALUES(?,?)',(session,json.dumps(result)));db.commit();db.close()
 (folder/'memory_query.json').write_text(json.dumps(query,ensure_ascii=False,indent=2),encoding='utf-8')
 (folder/'search_memory_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
 (folder/'color_observations.json').write_text(json.dumps(events,ensure_ascii=False,indent=2),encoding='utf-8')
 (folder/'operator_confirmation.json').write_text(json.dumps({'source':'direct user reply','fully_stopped':True,'no_collisions':True,'scope':'entire search route'},indent=2),encoding='utf-8')
 print(json.dumps({k:v for k,v in result.items() if k!='objects'},ensure_ascii=False))
 print(json.dumps([{'color':m['color'],'frames':m['complete_evidence_frames'],'event':m['selected_evidence']['event_id'],'bbox':m['selected_evidence']['candidate']['bbox_xywh']} for m in retrieved]))
if __name__=='__main__':main()

