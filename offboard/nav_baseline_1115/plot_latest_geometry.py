import pathlib,json,sqlite3,math,numpy as np
import cv2
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan
import baseline
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
g=json.loads((mp/'raw_grid.json').read_text());ar=np.array(g['data']).reshape(g['height'],g['width']);res=g['resolution'];ox,oy=g['origin']
im=np.full((1200,1000,3),220,np.uint8)
def px(x,y):return int((x+1)*200),int((4-y)*200)
for iy,ix in np.ndindex(ar.shape):
 x,y=ox+ix*res,oy+iy*res
 color=(250,250,250) if ar[iy,ix]==0 else (50,50,50) if ar[iy,ix]>=65 else (205,205,205)
 cv2.rectangle(im,px(x,y),px(x+res,y+res),color,-1)
for x in np.arange(-1,4.1,.5):cv2.line(im,px(x,-2),px(x,4),(190,190,190),1);cv2.putText(im,str(round(x,1)),px(x,0),0,.4,(0,0,0),1)
for y in np.arange(-2,4.1,.5):cv2.line(im,px(-1,y),px(4,y),(190,190,190),1);cv2.putText(im,str(round(y,1)),px(0,y),0,.4,(0,0,0),1)
for trial,pose,color,label in [('20261115_185303',[0,0,0],'blue','A scan'),('20261115_185838',[.25,0,0],'red','Stopped scan at measured x=.25; yaw=0 hypothesis')]:
 con=sqlite3.connect('file:'+str(r/'trials'/trial/'sensors.sqlite3')+'?mode=ro',uri=True)
 row=con.execute("select cdr from samples where topic='/scan_raw' order by id limit 1 offset 50").fetchone();con.close();m=deserialize_message(row[0],LaserScan)
 rr=np.array(m.ranges);a=m.angle_min+np.arange(len(rr))*m.angle_increment;v=np.isfinite(rr)&(rr>.3)&(rr<8)
 pts=np.column_stack((.0959394347-rr[v]*np.cos(a[v]),-.0000103974-rr[v]*np.sin(a[v])))+pose[:2]
 for x,y in pts:cv2.circle(im,px(x,y),2,(220,50,20) if color=='blue' else (20,20,230),-1)
 for x,y in pts[rr[v]<=3]:cv2.circle(im,px(x,y),4,(220,50,20) if color=='blue' else (20,20,230),1)
cv2.line(im,px(0,0),px(1.14,0),(0,160,0),3)
cv2.putText(im,'Blue=A; Red=measured .25m, yaw0 hypothesis; circles <=3m',(20,25),0,.65,(0,0,0),2)
cv2.imwrite(str(r/'reference_geometry_comparison.png'),im);print(r/'reference_geometry_comparison.png')
