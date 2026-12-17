import json,pathlib,sqlite3,cv2,numpy as np,time
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CameraInfo,CompressedImage
import baseline
r=baseline.session();meta=json.loads((r/'manifest.json').read_text())
out={}
out['gyro']=json.loads(baseline.remote_python(f'''import json,pathlib,numpy as np
rows=[]
for line in pathlib.Path({(meta['robot_runtime']+'/driver_evidence.jsonl')!r}).open():
 d=json.loads(line)
 if d['topic']=='/ros_robot_controller/imu_raw' and 1794735984<d['time']<1794736034:rows.append([d['time'],*d['angular_velocity']])
a=np.array(rows);bias=np.median(a[a[:,0]<1794736003,1:],axis=0)
v=a[(a[:,0]>=1794736004)&(a[:,0]<=1794736020)];angle=np.trapz(v[:,1:]-bias,v[:,0],axis=0)
print(json.dumps(dict(samples=len(a),bias=bias.tolist(),integrated_change_degrees=np.rad2deg(angle).tolist(),not_absolute_attitude=True)))'''))
db=r/'trials/20261115_174455/sensors.sqlite3';con=sqlite3.connect('file:'+str(db)+'?mode=ro',uri=True)
row=con.execute("select cdr from samples where topic='/trace/rgb/camera_info' limit 1").fetchone();ci=deserialize_message(row[0],CameraInfo);con.close()
k=np.array(ci.k).reshape(3,3)
old=cv2.imread(str(r/'scene_1794735044128730517.jpg'));new=cv2.imread(str(r/'scene_1794736374079341549.jpg'))
k[0]*=old.shape[1]/ci.width;k[1]*=old.shape[0]/ci.height
orb=cv2.ORB_create(4000);mask=np.zeros(old.shape[:2],np.uint8);mask[:300]=255
a,da=orb.detectAndCompute(old,mask);b,db=orb.detectAndCompute(new,mask)
matches=cv2.BFMatcher(cv2.NORM_HAMMING).knnMatch(da,db,k=2);good=[m for m,n in matches if m.distance<.7*n.distance]
pa=np.array([a[m.queryIdx].pt for m in good]);pb=np.array([b[m.trainIdx].pt for m in good]);h,inliers=cv2.findHomography(pa,pb,cv2.RANSAC,2.)
out['camera']={'matches':len(good),'inliers':int(inliers.sum()),'homography':h.tolist(),'K':k.tolist(),'intrinsic_source_size':[ci.width,ci.height],'image_size':[old.shape[1],old.shape[0]],'solutions':[],'no_independent_planar_depth_truth':True}
count,rs,ts,ns=cv2.decomposeHomographyMat(h,k)
for rot,t,n in zip(rs,ts,ns):
 vector=cv2.Rodrigues(rot)[0].ravel();out['camera']['solutions'].append({'rotation_vector_degrees':np.rad2deg(vector).tolist(),'t_over_plane_depth':t.ravel().tolist(),'normal':n.ravel().tolist()})
baseline.save(r/'attitude_diagnostic.json',out);print(json.dumps(out),flush=True)
