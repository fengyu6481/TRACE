"""Append-only three-color recheck and latest-memory pointers. Offline only; no motion."""
import argparse,hashlib,json,sqlite3,time,sys
from pathlib import Path
import cv2
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from memory.ingest_color_search import detect,VERSION

def main():
 p=argparse.ArgumentParser();p.add_argument('--run-dir',required=True);p.add_argument('--database',required=True);a=p.parse_args()
 root=Path(a.run_dir).resolve();session=root.name;previous='search_20261112_192415';db=sqlite3.connect(a.database);db.execute('PRAGMA foreign_keys=ON')
 baseline={m['color']:m for m in [json.loads(r[0]) for r in db.execute('SELECT memory_json FROM color_search_memory WHERE session_id=?',(previous,))]}
 assert set(baseline)=={'red','blue','green'}
 pre=json.loads((root/'preflight.json').read_text());stop=json.loads((root/'final_stop.json').read_text())
 db.executescript('''
 CREATE TABLE IF NOT EXISTS color_recheck_sessions(session_id TEXT PRIMARY KEY,previous_session_id TEXT NOT NULL,result_json TEXT NOT NULL);
 CREATE TABLE IF NOT EXISTS color_recheck_frames(event_id TEXT PRIMARY KEY,session_id TEXT NOT NULL,capture_unix REAL NOT NULL,image_path TEXT NOT NULL,image_sha256 TEXT NOT NULL,metadata_json TEXT NOT NULL);
 CREATE TABLE IF NOT EXISTS color_recheck_evidence(event_id TEXT NOT NULL,color TEXT NOT NULL,status TEXT NOT NULL,evidence_json TEXT NOT NULL,PRIMARY KEY(event_id,color),FOREIGN KEY(event_id) REFERENCES color_recheck_frames(event_id));
 CREATE TABLE IF NOT EXISTS color_memory_updates(update_id TEXT PRIMARY KEY,object_id TEXT NOT NULL,session_id TEXT NOT NULL,prior_event_id TEXT NOT NULL,new_event_id TEXT NOT NULL,update_unix REAL NOT NULL,update_json TEXT NOT NULL,FOREIGN KEY(new_event_id) REFERENCES color_recheck_frames(event_id));
 CREATE TABLE IF NOT EXISTS color_memory_latest(object_id TEXT PRIMARY KEY,update_id TEXT NOT NULL,FOREIGN KEY(update_id) REFERENCES color_memory_updates(update_id));
 CREATE TABLE IF NOT EXISTS color_recheck_queries(query_id TEXT PRIMARY KEY,session_id TEXT NOT NULL,query_unix REAL NOT NULL,result_json TEXT NOT NULL);
 ''')
 frames=[('start',root/'start.jpg',pre['image_capture_unix'],'stationary')]
 for path in sorted(root.glob('*/sweep_*.json')):
  m=json.loads(path.read_text());frames.append((path.parent.name+'/'+path.stem,path.with_suffix('.jpg'),m['image_capture_unix'],'moving_rotation'))
 for path in sorted(root.glob('*/observation.json')):
  m=json.loads(path.read_text());frames.append((path.parent.name,path.with_suffix('.jpg'),m['image_capture_unix'],'stationary'))
 for path in sorted(root.glob('final_*.json')):
  if path.stem=='final_stop':continue
  m=json.loads(path.read_text());frames.append((path.stem,path.with_suffix('.jpg'),m['image_capture_unix'],'stationary'))
 frames.sort(key=lambda v:v[2]);events={};complete={c:[] for c in baseline}
 for name,path,stamp,mode in frames:
  event=session+':'+name;digest=hashlib.sha256(path.read_bytes()).hexdigest();r=db.execute('SELECT image_sha256 FROM color_recheck_frames WHERE event_id=?',(event,)).fetchone()
  if r and r[0]!=digest:raise ValueError('Event payload conflict')
  colors=detect(path);metadata={'sampling_mode':mode,'viewpoint_id':name,'robot_map_pose':None,'object_map_position':None,'detector_version':VERSION,'world_frame_not_available':True}
  db.execute('INSERT OR IGNORE INTO color_recheck_frames VALUES(?,?,?,?,?,?)',(event,session,stamp,str(path),digest,json.dumps(metadata)))
  record={'event_id':event,'name':name,'capture_unix':stamp,'image_path':str(path),'mode':mode,'colors':colors};events[name]=record
  for color,evidence in colors.items():
   db.execute('INSERT OR IGNORE INTO color_recheck_evidence VALUES(?,?,?,?)',(event,color,evidence['status'],json.dumps(evidence)))
   if evidence['status']=='complete_color_evidence':complete[color].append(record)
 comparison=json.loads((root/'background_comparison.json').read_text());align={m['color']:m for m in comparison}
 choices={'green':'start','blue':'sweep_left/sweep_018','red':'red_new_view'}
 updates=[]
 for color,view in choices.items():
  new=events[view];old=baseline[color];assert new['colors'][color]['status']=='complete_color_evidence';assert len(set(r['capture_unix'] for r in complete[color]))>=2;assert new['capture_unix']>old['last_observed_unix']
  moved=color=='red'
  location={'observation_viewpoint':view,'image_path':new['image_path'],'bbox_xywh':new['colors'][color]['candidates'][0]['bbox_xywh'],'description':{'green':'原最终观察方向的地垫上，电脑桌前；新旧固定背景下图像位置一致','blue':'机器人展示架前方地垫；固定背景配准后与旧图像位置基本一致','red':'另一侧双椅电脑桌边，接近地垫与浅色地面的交界'}[color],'map_coordinates':None,'position_type':'qualitative scene location and camera observation viewpoint'}
  u={'update_id':session+':'+color,'object_id':old['object_id'],'color':color,'previous_session_id':previous,'session_id':session,'prior_event_id':old['selected_evidence']['event_id'],'new_event_id':new['event_id'],'previous_image':old['selected_evidence']['image_path'],'new_image':new['image_path'],'capture_unix':new['capture_unix'],'last_observed_unix':max(r['capture_unix'] for r in complete[color]),'recheck_state':'fresh_color_evidence_confirmed_under_controlled_identity_assumption','location_change':'relocation_supported_by_scene_evidence' if moved else 'consistent_with_prior_scene_location','current_location':location,'motion_inferred':moved,'movement_distance_m':None,'exact_unchanged_position_proven':False,'association_assumption':'same controlled experiment, exactly one block per color; color identity only','complete_fresh_frames':len(complete[color]),'negative_evidence_used':False,'spatial_evidence':{'type':'new red observed by opposite desk landmarks across repeated sweep frames plus stationary frames; old region visually swept','metric_displacement_proven':False,'old_absence_alone_not_used':True} if moved else align[color],'fresh_evidence_mode':new['mode'],'limitations':'No calibrated camera/base TF or metric object map position. Pixel comparison is scene consistency, not world-coordinate proof.'}
  db.execute('INSERT OR IGNORE INTO color_memory_updates VALUES(?,?,?,?,?,?,?)',(u['update_id'],u['object_id'],session,u['prior_event_id'],u['new_event_id'],time.time(),json.dumps(u,ensure_ascii=False)))
  existing=db.execute('SELECT update_json FROM color_memory_updates WHERE update_id=?',(u['update_id'],)).fetchone();u=json.loads(existing[0])
  current=db.execute('SELECT u.update_json FROM color_memory_latest l JOIN color_memory_updates u ON l.update_id=u.update_id WHERE l.object_id=?',(u['object_id'],)).fetchone()
  if not current or json.loads(current[0])['last_observed_unix']<=u['last_observed_unix']:db.execute('INSERT OR REPLACE INTO color_memory_latest VALUES(?,?)',(u['object_id'],u['update_id']))
  updates.append(u)
  im=cv2.imread(new['image_path']);x,y,w,h=location['bbox_xywh'];cv2.rectangle(im,(x-3,y-3),(x+w+3,y+h+3),(0,220,255),2);cv2.putText(im,color+(' relocated' if moved else ' rechecked'),(10,25),cv2.FONT_HERSHEY_SIMPLEX,.7,(0,200,255),2);cv2.imwrite(str(root/(color+'_updated.jpg')),im)
 motions=[json.loads(p.read_text()) for p in root.glob('*/summary.json')];assert len(motions)==3;assert all(m['stop_reason']=='pulse_budget_complete' and m['controller_zero_state_confirmed'] for m in motions);assert stop['controller_zero_state_confirmed']
 counts={'frames':len(frames),'color_evidence_rows':len(frames)*3,'memory_updates':len(updates)}
 result={'session_id':session,'previous_session_id':previous,'status':'three_objects_rechecked_and_memory_updated','counts':counts,'motion_segments':len(motions),'motion_elapsed_s':sum(m['elapsed_seconds'] for m in motions),'nominal_translation_m':sum(m['nominal_command_distance_m'] for m in motions),'route':'two continuous left sweeps then right turn to stationary red view; no translation required','initial_battery_mv':pre['battery_mv'],'final_battery_mv':stop['battery_mv'],'object_updates':updates,'controller_zero_state_confirmed':True,'onsite_confirmation':'User confirmed fully stopped and no collision during all three turns','autonomy':'assistant-directed supervised visual recheck; not autonomous navigation','metric_object_coordinates_available':False,'old_memory_preserved':True,'notes':'red_new_view recorded a ROS subscriber shutdown-thread exception after result and stop; preserved as limitation'}
 db.execute('INSERT OR IGNORE INTO color_recheck_sessions VALUES(?,?,?)',(session,previous,json.dumps(result,ensure_ascii=False)));db.commit();db.close()
 # Separate new connection: verify latest pointer follows this session and original history remains unchanged.
 db=sqlite3.connect(a.database);retrieved=[json.loads(r[0]) for r in db.execute('SELECT u.update_json FROM color_memory_latest l JOIN color_memory_updates u ON l.update_id=u.update_id WHERE u.session_id=? ORDER BY u.object_id',(session,))];assert len(retrieved)==3
 assert set(r['color'] for r in retrieved)=={'red','green','blue'};assert db.execute('SELECT COUNT(*) FROM color_search_memory WHERE session_id=?',(previous,)).fetchone()[0]==3
 assert db.execute('PRAGMA integrity_check').fetchone()[0]=='ok' and not db.execute('PRAGMA foreign_key_check').fetchall()
 assert db.execute('SELECT COUNT(*) FROM color_recheck_frames WHERE session_id=?',(session,)).fetchone()[0]==len(frames)
 for path,digest in db.execute('SELECT image_path,image_sha256 FROM color_recheck_frames WHERE session_id=?',(session,)):assert hashlib.sha256(Path(path).read_bytes()).hexdigest()==digest
 query={'query_id':session+':updated_readback','query_unix':time.time(),'objects':retrieved};db.execute('INSERT OR IGNORE INTO color_recheck_queries VALUES(?,?,?,?)',(query['query_id'],session,query['query_unix'],json.dumps(query,ensure_ascii=False)));db.commit();db.close()
 (root/'recheck_result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');(root/'updated_memory_query.json').write_text(json.dumps(query,ensure_ascii=False,indent=2),encoding='utf-8');(root/'all_color_evidence.json').write_text(json.dumps(list(events.values()),ensure_ascii=False,indent=2),encoding='utf-8');(root/'operator_confirmation.json').write_text(json.dumps({'source':'direct user reply','fully_stopped':True,'no_collisions':True,'scope':'all three turns'},indent=2),encoding='utf-8')
 print(json.dumps({k:v for k,v in result.items() if k!='object_updates'},ensure_ascii=False));print(json.dumps([{'color':u['color'],'change':u['location_change'],'fresh_frames':u['complete_fresh_frames'],'view':u['current_location']['observation_viewpoint']} for u in retrieved]))
if __name__=='__main__':main()

