"""Locate pink floor markers using calibrated RGB-D and acquisition-time TF."""
import collections,json,math,pathlib,time
import cv2,numpy as np,rclpy
from scipy.spatial.transform import Rotation
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
from sensor_msgs.msg import Image,CameraInfo
from cv_bridge import CvBridge
from tf2_ros import Buffer,TransformListener
import baseline as b
r=b.session();out=r/('visual_markers_'+time.strftime('%H%M%S'));out.mkdir(exist_ok=True)
session_meta=json.loads((r/'manifest.json').read_text());anchor=session_meta.get('fixed_local_map_anchor')
rclpy.init();n=rclpy.create_node('trace_visual_marker_capture',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();listener=TransformListener(tf,n);bridge=CvBridge();colors=collections.deque(maxlen=8);depths=collections.deque(maxlen=8);infos=[]
subs=[n.create_subscription(Image,'/trace/rgb/image_raw',colors.append,qos_profile_sensor_data),
 n.create_subscription(Image,'/trace/depth/image_raw',depths.append,QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)),
 n.create_subscription(CameraInfo,'/trace/rgb/camera_info',lambda m:infos.append(m) if len(infos)<2 else infos.__setitem__(-1,m),qos_profile_sensor_data)]
def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
def transform(frame,tm):
 t=tf.lookup_transform('odom' if anchor else 'map',frame,rclpy.time.Time.from_msg(tm)).transform;q=t.rotation
 rot=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();tr=np.array([t.translation.x,t.translation.y,t.translation.z])
 if anchor:
  ar=Rotation.from_euler('z',anchor[2]).as_matrix();tr=ar@tr+np.r_[anchor[:2],0.];rot=ar@rot
 return rot,tr
last=0.;index=0;records=[];start=time.monotonic()
try:
 while time.monotonic()-start<420:
  rclpy.spin_once(n,timeout_sec=.01)
  if not colors or not depths or not infos or time.monotonic()-last<.7:continue
  color=colors[-1];dep=min(depths,key=lambda m:abs(stamp(m)-stamp(color)))
  if abs(stamp(dep)-stamp(color))>.05 or n.get_clock().now().nanoseconds*1e-9-stamp(color)>.5:continue
  try:rot,tr=transform(color.header.frame_id,color.header.stamp)
  except Exception:continue
  im=bridge.imgmsg_to_cv2(color,'bgr8');raw=bridge.imgmsg_to_cv2(dep,'passthrough');info=infos[-1]
  if im.shape[:2]!=raw.shape[:2] or info.width!=im.shape[1]:continue
  k=np.array(info.k).reshape(3,3);dist=np.array(info.d);hsv=cv2.cvtColor(im,cv2.COLOR_BGR2HSV)
  blue=cv2.inRange(hsv,np.array([85,65,55]),np.array([135,255,255]))
  white=cv2.inRange(hsv,np.array([0,0,150]),np.array([179,75,255]))
  pink=cv2.inRange(hsv,np.array([140,25,100]),np.array([179,255,255]))
  channels=im.astype(float);pink[(channels[:,:,2]<channels[:,:,1]*1.10)|(channels[:,:,0]<channels[:,:,1]*.93)]=0
  # Auto exposure washes the pale pink paper nearly white. Restrict these
  # extra candidates to the floor view; calibrated depth rejects furniture.
  pale=cv2.inRange(hsv,np.array([0,0,200]),np.array([179,85,255]));pale[:int(im.shape[0]*.6)]=0
  pink=cv2.bitwise_or(pink,pale)
  contours,_=cv2.findContours(pink,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE);markers=[];annotated=im.copy()
  def pixels_to_world(pixels,z):
   xy=cv2.undistortPoints(np.asarray(pixels,np.float32).reshape(-1,1,2),k,dist).reshape(-1,2)
   rays=np.c_[xy,np.ones(len(xy))];return (rays*np.asarray(z)[:,None])@rot.T+tr
  zz=raw.astype(float)*(.001 if dep.encoding=='16UC1' else 1.)
  # Above-ground compact colored regions provide bottle direction candidates.
  bottles=[]
  for name,mask in [('blue',blue),('white',white)]:
   yy,xx=np.where((mask>0)&(zz>.25)&(zz<3.))
   if len(xx)>3000:xx,yy=xx[::3],yy[::3]
   if not len(xx):continue
   points=pixels_to_world(np.c_[xx,yy],zz[yy,xx]);good=(points[:,2]>.035)&(points[:,2]<.45)
   points=points[good];xx=xx[good];yy=yy[good]
   if len(points)<4:continue
   # Cluster in image space, then verify measured 3-D extent.
   sm=np.zeros(im.shape[:2],np.uint8);sm[yy,xx]=255;sm=cv2.morphologyEx(sm,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
   count,labels,stats,centroids=cv2.connectedComponentsWithStats(sm)
   for label in range(1,count):
    sel=labels[yy,xx]==label;p=points[sel]
    if len(p)<4 or np.ptp(p[:,:2],axis=0).max()>.30:continue
    center=np.median(p,axis=0)
    bottles.append(dict(color=name,xyz=center.tolist(),points=len(p),pixel=centroids[label].tolist(),bbox=stats[label,:4].tolist()))
  # Transparent bottles often have no valid depth. Their visible contact
  # with the floor still defines a ray/ground position; retain this method.
  for name,mask in [('blue',blue),('white',white)]:
   mask=mask.copy();mask[:int(im.shape[0]*.45)]=0
   mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
   cs,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
   for cc in cs:
    x,y,w,h=cv2.boundingRect(cc)
    if cv2.contourArea(cc)<8 or h<8 or h<w*.65 or w>65 or y+h>=im.shape[0]-1:continue
    u=x+w/2;v=y+h
    xy=cv2.undistortPoints(np.array([[[u,v]]],np.float32),k,dist).reshape(2);direction=rot@np.r_[xy,1.]
    if direction[2]>=-.03:continue
    length=-tr[2]/direction[2]
    if not .30<length<2.:continue
    xyz=tr+direction*length
    bottles.append(dict(color=name,xyz=xyz.tolist(),pixel=[u,v],bbox=[x,y,w,h],method='visible_bottle_foot_ground_ray',clipped=bool(x==0 or x+w>=im.shape[1]-1)))
  for contour in contours:
   area=cv2.contourArea(contour);x,y,w,h=cv2.boundingRect(contour)
   if area<5 or area>2500 or w<3 or h<2 or y<im.shape[0]*.45:continue
   mm=cv2.moments(contour)
   if not mm['m00']:continue
   u,v=mm['m10']/mm['m00'],mm['m01']/mm['m00']
   ray=cv2.undistortPoints(np.array([[[u,v]]],np.float32),k,dist).reshape(2);direction=rot@np.r_[ray,1.]
   if direction[2]>=-.02:continue
   length=-tr[2]/direction[2]
   if not .25<length<3.:continue
   floor=tr+direction*length
   mask=np.zeros(im.shape[:2],np.uint8);cv2.drawContours(mask,[contour],-1,255,-1);yy,xx=np.where((mask>0)&(zz>.25)&(zz<3.))
   depth_xyz=np.median(pixels_to_world(np.c_[xx,yy],zz[yy,xx]),axis=0) if len(xx)>=3 else None
   if depth_xyz is not None and (abs(depth_xyz[2])>.10 or np.linalg.norm(depth_xyz[:2]-floor[:2])>.16):continue
   assoc=[o for o in bottles if .25<np.linalg.norm(np.array(o['xyz'][:2])-floor[:2])<.90]
   target=depth_xyz if depth_xyz is not None else floor
   marker=dict(pixel=[u,v],bbox=[x,y,w,h],area=area,clipped=bool(y+h>=im.shape[0]-1 or x==0 or x+w>=im.shape[1]-1),
    floor_xyz=floor.tolist(),depth_xyz=depth_xyz.tolist() if depth_xyz is not None else None,
    target_xy=target[:2].tolist(),method='registered_depth_and_floor_ray' if depth_xyz is not None else 'calibrated_ray_floor_intersection',bottle_candidates=assoc)
   markers.append(marker);cv2.rectangle(annotated,(x,y),(x+w,y+h),(0,255,0),1);cv2.circle(annotated,(int(u),int(v)),2,(0,0,255),-1)
  last=time.monotonic();index+=1
  record=dict(stamp=stamp(color),received_at=time.time(),frame=color.header.frame_id,coordinate_basis='scan_anchored_checked_odometry' if anchor else 'live_AMCL',camera_translation_map=tr.tolist(),
   camera_rotation_map=rot.tolist(),intrinsics=k.tolist(),distortion=dist.tolist(),depth_skew=stamp(dep)-stamp(color),markers=markers,bottles=bottles)
  if markers or index%5==0:
   path=out/('frame_%04d'%index);cv2.imwrite(str(path)+'.jpg',im);cv2.imwrite(str(path)+'_annotated.jpg',cv2.resize(annotated,None,fx=2,fy=2));b.save(path.with_suffix('.json'),record)
  if markers:
   records.append(record);b.save(out/'detections.json',records)
  b.save(out/'latest.json',record)
  if index%5==0:print('VISUAL_MARKERS',index,len(markers),[(m['target_xy'],m['clipped']) for m in markers],flush=True)
except KeyboardInterrupt:pass
finally:n.destroy_node();rclpy.try_shutdown()
