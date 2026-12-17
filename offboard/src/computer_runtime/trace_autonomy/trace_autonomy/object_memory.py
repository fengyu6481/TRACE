import json,sqlite3,uuid,datetime,math
import numpy as np

class ObjectMemory:
 def __init__(self,path):
  self.db=sqlite3.connect(str(path),check_same_thread=False)
  self.db.execute('PRAGMA journal_mode=WAL')
  self.db.executescript("""
CREATE TABLE IF NOT EXISTS autonomy_events(event_id TEXT PRIMARY KEY,stamp TEXT,map_id TEXT,kind TEXT,payload TEXT);
CREATE TABLE IF NOT EXISTS autonomy_latest(map_id TEXT,color TEXT,event_id TEXT,x REAL,y REAL,z REAL,sigma REAL,status TEXT,PRIMARY KEY(map_id,color));
""")
 def event(self,map_id,kind,payload):
  key=uuid.uuid4().hex
  self.db.execute('INSERT INTO autonomy_events VALUES(?,?,?,?,?)',(key,datetime.datetime.now(datetime.timezone.utc).isoformat(),map_id,kind,json.dumps(payload,ensure_ascii=False)))
  self.db.commit()
  return key
 def latest(self,map_id,color):
  row=self.db.execute('SELECT x,y,z,sigma,status,event_id FROM autonomy_latest WHERE map_id=? AND color=?',(map_id,color)).fetchone()
  return dict(zip(['x','y','z','sigma','status','event_id'],row)) if row else None
 def confirm(self,map_id,color,samples,quality):
  if len(samples)<2:return None
  coords=np.array([s['position'] for s in samples])
  center=np.median(coords,axis=0)
  good=np.linalg.norm(coords-center,axis=1)<.12
  if good.sum()<2:return None
  # Multiple separated surfaces of same color remain ambiguous.
  if not good.all():return None
  sigma=max(.06,float(np.max(np.std(coords[good],axis=0))),max(s.get('sigma',.06) for s in samples))
  old=self.latest(map_id,color);change='first_seen'
  if old:
   displacement=math.hypot(center[0]-old['x'],center[1]-old['y'])
   change='moved' if displacement>.2 and displacement>3*math.hypot(sigma,old['sigma']) else ('uncertain_change' if displacement>.2 else 'reobserved')
  payload=dict(color=color,position=center.tolist(),sigma=sigma,change=change,quality=quality,samples=samples,previous=old)
  key=self.event(map_id,'object_confirmed',payload)
  self.db.execute('INSERT OR REPLACE INTO autonomy_latest VALUES(?,?,?,?,?,?,?,?)',(map_id,color,key,*[float(v) for v in center],sigma,'estimated'))
  self.db.commit()
  return payload
