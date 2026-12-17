"""Check true 3-D laser extrinsics and current fixed-pose map residuals."""
import argparse,json,time,math,pathlib
import numpy as np,rclpy,cv2
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer,TransformListener
import baseline as b
parser=argparse.ArgumentParser();parser.add_argument('--map-folder');parser.add_argument('--candidate-anchor',action='store_true');args=parser.parse_args()
r=b.session();meta=json.loads((r/'manifest.json').read_text());mp=r/args.map_folder if args.map_folder else pathlib.Path(meta['reference_manifest']).parent
g=json.loads((mp/'raw_grid.json').read_text());a=np.array(g['data']).reshape(g['height'],g['width']);yy,xx=np.where(a>=65);res=g['resolution'];ox,oy=g['origin'];tree=cKDTree(np.c_[ox+(xx+.5)*res,oy+(yy+.5)*res])
rclpy.init();n=rclpy.create_node('audit_current_epoch_scan',parameter_overrides=[Parameter('use_sim_time',value=True)]);tf=Buffer();tl=TransformListener(tf,n);scans=[];sub=n.create_subscription(LaserScan,'/scan_raw',scans.append,qos_profile_sensor_data)
end=time.monotonic()+5
try:
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 m=scans[-1];ex=tf.lookup_transform('base_footprint',m.header.frame_id,rclpy.time.Time()).transform;q=ex.rotation;rot=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()[:2,:2];tr=np.array([ex.translation.x,ex.translation.y]);pose=tf.lookup_transform('map','base_footprint',rclpy.time.Time()).transform;q=pose.rotation;origin=np.array([pose.translation.x,pose.translation.y,2*math.atan2(q.z,q.w)])
 old_origin=origin.copy()
 if args.candidate_anchor:
  anchor=json.loads((mp/'result.json').read_text())['map_from_odom'];od=tf.lookup_transform('odom','base_footprint',rclpy.time.Time()).transform;q=od.rotation;oyaw=2*math.atan2(q.z,q.w);cc,ss=math.cos(anchor[2]),math.sin(anchor[2]);origin=np.array([anchor[0]+cc*od.translation.x-ss*od.translation.y,anchor[1]+ss*od.translation.x+cc*od.translation.y,math.atan2(math.sin(anchor[2]+oyaw),math.cos(anchor[2]+oyaw))])
 rr=np.array(m.ranges);aa=m.angle_min+np.arange(len(rr))*m.angle_increment;valid=np.isfinite(rr)&(rr>=.3)&(rr<=4);cloud=np.c_[rr[valid]*np.cos(aa[valid]),rr[valid]*np.sin(aa[valid])]@rot.T+tr
 def world(pose):
  c,s=math.cos(pose[2]),math.sin(pose[2]);return cloud@np.array([[c,s],[-s,c]])+pose[:2]
 def metric(pose):
  d=tree.query(world(pose))[0];return {'rays':len(d),'median':float(np.median(d)),'p95':float(np.percentile(d,95)),'fraction10cm':float(np.mean(d<=.1))}
 fit=least_squares(lambda p:tree.query(world(p))[0],origin,bounds=(origin-[.2,.2,.3],origin+[.2,.2,.3]),loss='soft_l1',f_scale=.03,max_nfev=200)
 fractions=[];hits=0;total=0
 for ms in scans:
  rs=np.array(ms.ranges);angles=ms.angle_min+np.arange(len(rs))*ms.angle_increment;valids=np.isfinite(rs)&(rs>=.3)&(rs<=4)
  cs=np.c_[rs[valids]*np.cos(angles[valids]),rs[valids]*np.sin(angles[valids])]@rot.T+tr
  co,si=math.cos(origin[2]),math.sin(origin[2]);ds=tree.query(cs@np.array([[co,si],[-si,co]])+origin[:2])[0]
  fractions.append(float(np.mean(ds<=.1)));hits+=int(np.sum(ds<=.1));total+=len(ds)
 out={'at':time.time(),'map_folder':str(mp),'candidate_anchor':args.candidate_anchor,'existing_map_pose':old_origin.tolist(),'scan_frame':m.header.frame_id,'temporal_agreement':{'scans':len(scans),'total_rays':total,'fraction10cm':hits/total,'per_scan_p10_p50_p90':np.percentile(fractions,[10,50,90]).tolist()},'laser_extrinsics':{'translation':tr.tolist(),'rotation_xyzw':[ex.rotation.x,ex.rotation.y,ex.rotation.z,ex.rotation.w],'rotation_2d':rot.tolist()},'current_pose':origin.tolist(),'current_metric':metric(origin),'best_local_pose':fit.x.tolist(),'best_metric':metric(fit.x),'no_pose_applied':True}
 b.save(r/'current_epoch_scan_audit.json',out);print(json.dumps(out))
 im=np.full((*a.shape,3),190,np.uint8);im[(a>=0)&(a<=25)]=250;im[a>=65]=20
 im=cv2.resize(cv2.flip(im,0),None,fx=6,fy=6,interpolation=cv2.INTER_NEAREST)
 def pixel(x,y):return (round((x-ox)/res*6),round((g['height']-1-(y-oy)/res)*6))
 for x,y in world(origin):cv2.circle(im,pixel(x,y),2,(0,0,255),-1)
 cv2.circle(im,pixel(*origin[:2]),5,(255,80,0),-1);cv2.imwrite(str(r/'current_epoch_scan_audit.png'),im)
finally:n.destroy_node();rclpy.try_shutdown()
