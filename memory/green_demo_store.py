"""Append-only observation events and single-target evidence queries."""
import hashlib,json,sqlite3
from pathlib import Path

class GreenMemory:
    def __init__(self,database):
        self.path=Path(database);self.path.parent.mkdir(parents=True,exist_ok=True)
        self.connection=sqlite3.connect(self.path)
        self.connection.row_factory=sqlite3.Row
        self.connection.executescript('''
        CREATE TABLE IF NOT EXISTS green_demo_observations(
          event_id TEXT PRIMARY KEY,session_id TEXT NOT NULL,patrol INTEGER NOT NULL,
          viewpoint_id TEXT NOT NULL,capture_unix REAL NOT NULL,image_path TEXT NOT NULL,
          image_sha256 TEXT NOT NULL,detection_json TEXT NOT NULL,motion_json TEXT NOT NULL);
        CREATE TABLE IF NOT EXISTS green_demo_queries(
          query_id TEXT PRIMARY KEY,session_id TEXT NOT NULL,query_unix REAL NOT NULL,
          target TEXT NOT NULL,history_event_id TEXT,result_json TEXT NOT NULL);
        ''')
    def observe(self,event_id,session_id,patrol,viewpoint_id,image_path,metadata,detection):
        image_path=Path(image_path).resolve();digest=hashlib.sha256(image_path.read_bytes()).hexdigest()
        self.connection.execute('INSERT OR IGNORE INTO green_demo_observations VALUES(?,?,?,?,?,?,?,?,?)',
          (event_id,session_id,patrol,viewpoint_id,metadata['image_capture_unix'],str(image_path),digest,json.dumps(detection),json.dumps(metadata)))
        old=self.connection.execute('SELECT image_sha256 FROM green_demo_observations WHERE event_id=?',(event_id,)).fetchone()
        if old['image_sha256']!=digest:raise ValueError('Event ID payload conflict')
        self.connection.commit()
    def last_confirmed(self,session_id,viewpoint_id=None):
        rows=self.connection.execute('SELECT * FROM green_demo_observations WHERE session_id=? ORDER BY capture_unix DESC',(session_id,)).fetchall()
        for row in rows:
            value=dict(row);d=json.loads(value['detection_json'])
            if d['status']=='detected' and (viewpoint_id is None or value['viewpoint_id']==viewpoint_id):
                value['detection']=d;value['position_semantics']='named scripted observation point; not measured map coordinates'
                return value
        return None
    def record_query(self,query_id,session_id,query_unix,history,result):
        self.connection.execute('INSERT INTO green_demo_queries VALUES(?,?,?,?,?,?)',
          (query_id,session_id,query_unix,'green_block',history['event_id'] if history else None,json.dumps(result)))
        self.connection.commit()
    def count(self,session_id):
        return self.connection.execute('SELECT COUNT(*) FROM green_demo_observations WHERE session_id=?',(session_id,)).fetchone()[0]
