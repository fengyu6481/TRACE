import sys,pathlib,json,sqlite3
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
import baseline
trial=pathlib.Path(sys.argv[1]);con=sqlite3.connect('file:'+str(trial/'sensors.sqlite3')+'?mode=ro',uri=True)
scans=[deserialize_message(r[0],LaserScan) for r in con.execute("select cdr from samples where topic='/scan_raw' order by id")];con.close()
a=scans[0].angle_min+np.arange(len(scans[0].ranges))*scans[0].angle_increment
rr=np.array([m.ranges for m in scans]);rr[(~np.isfinite(rr))|(rr<.3)|(rr>8.)]=np.nan
first=np.nanmedian(rr[:40],axis=0);last=np.nanmedian(rr[-40:],axis=0)
svg=['<svg xmlns="http://www.w3.org/2000/svg" width="900" height="700" viewBox="0 0 900 700"><rect width="900" height="700" fill="white"/>']
colors=['#0066cc','#ff8800','#009966']
for x in range(-2,7):
 svg.append(f'<path d="M {200+x*80} 30 V 670" stroke="#ddd"/><text x="{200+x*80}" y="685" font-size="12">{x}m X</text>')
for y in range(-3,5):svg.append(f'<path d="M 30 {370-y*80} H 850" stroke="#ddd"/>')
for i,label in [(0,'start'),(len(scans)//2,'middle'),(len(scans)-1,'end')]:
 r=rr[i];j=['start','middle','end'].index(label);color=colors[j]
 for x,y in zip(.0959394-r*np.cos(a),-r*np.sin(a)):
  if np.isfinite(x) and np.isfinite(y):svg.append(f'<circle cx="{200+x*80:.2f}" cy="{370-y*80:.2f}" r="1.3" fill="{color}"/>')
 svg.append(f'<text x="{40+j*130}" y="20" fill="{color}">{label}</text>')
svg.append('</svg>');(baseline.session()/'static_scan_change.svg').write_text(''.join(svg))
out=[]
for i in range(0,len(a),90):
 g=np.isfinite(first[i:i+90])&np.isfinite(last[i:i+90]);d=last[i:i+90]-first[i:i+90]
 if g.any():out.append({'ray_start':i,'valid':int(g.sum()),'initial_range_median':float(np.median(first[i:i+90][g])),'change_median':float(np.median(d[g])),'change_p10_p90':np.percentile(d[g],[10,90]).tolist()})
baseline.save(baseline.session()/'static_range_change.json',out);print(json.dumps(out))
