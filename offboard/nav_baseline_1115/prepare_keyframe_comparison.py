import pathlib,json,sqlite3,baseline
r=baseline.session();out=r/'combined_A_short_turn';out.mkdir(exist_ok=False)
db=sqlite3.connect(out/'sensors.sqlite3');db.execute('CREATE TABLE samples(id INTEGER PRIMARY KEY,topic TEXT,type TEXT,received_ns INTEGER,stamp_ns INTEGER,cdr BLOB)')
for name,limit in [('20261115_185303',60),('20261115_185739',None),('20261115_192401',None),('20261115_192501',120)]:
 con=sqlite3.connect('file:'+str(r/'trials'/name/'sensors.sqlite3')+'?mode=ro',uri=True)
 for topic in ('/tf_static','/scan_raw'):
  rows=con.execute('select topic,type,received_ns,stamp_ns,cdr from samples where topic=? order by id'+(' limit '+str(limit) if limit else ''),(topic,)).fetchall();db.executemany('insert into samples(topic,type,received_ns,stamp_ns,cdr) values(?,?,?,?,?)',rows)
 con.close()
db.commit();db.close()
source=(baseline.ROOT/'trace_autonomy/trace_autonomy/line_odometry.py').read_text();(r/'line_odometry_before_keyframe.py').write_text(source)
source=source.replace('(np.linalg.norm(local[:2])>.5 or abs(local[2])>.5)','(np.linalg.norm(local[:2])>.15 or abs(local[2])>.12)')
source=source.replace('np.linalg.norm(relative(k,pose)[:2])>.3 or abs(relative(k,pose)[2])>.4','np.linalg.norm(relative(k,pose)[:2])>.12 or abs(relative(k,pose)[2])>.10')
# Reference constructor still requires120 valid normals, fit count/RMS unchanged.
compile(source,'candidate','exec');(r/'line_odometry_keyframe_candidate.py').write_text(source);print(out)
