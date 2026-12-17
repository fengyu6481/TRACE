import json,time,math
import numpy as np,rclpy
from scipy.spatial.transform import Rotation
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy,DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer,TransformListener
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());anchor=json.loads((r/'site_anchor_current.json').read_text());sa=anchor['site_from_odom']
rclpy.init();n=rclpy.create_node('audit_P1_obstacle',parameter_overrides=[Parameter('use_sim_time',value=True)]);tf=Buffer();tl=TransformListener(tf,n);clouds=[];maps={}
subs=[n.create_subscription(PointCloud2,'/trace/depth/points',clouds.append,QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE))]
for topic in ('/global_costmap/costmap','/local_costmap/costmap'):
 subs.append(n.create_subscription(OccupancyGrid,topic,lambda x,k=topic:maps.__setitem__(k,x),QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
try:
 end=time.monotonic()+5
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 cloud=clouds[-1];pts=np.ndarray((cloud.width,3),dtype='<f4',buffer=cloud.data,strides=(cloud.point_step,4));t=tf.lookup_transform('odom',cloud.header.frame_id,rclpy.time.Time()).transform;q=t.rotation;rot=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix();world=pts@rot.T+np.array([t.translation.x,t.translation.y,t.translation.z]);c,s=math.cos(sa[2]),math.sin(sa[2]);site=world[:,:2]@np.array([[c,s],[-s,c]])+sa[:2]
 near=(np.abs(site[:,0]-1)<.35)&(np.abs(site[:,1]-3)<.35);height=(world[:,2]>=.035)&(world[:,2]<=.6)
 report={'at':time.time(),'depth_points':len(pts),'points_near_P1':int(near.sum()),'near_P1_above_minheight':int((near&height).sum()),'near_P1_points_site_xyz':np.column_stack((site[near],world[near,2])).tolist(),'costmaps':{}}
 for key,m in maps.items():
  a=np.asarray(m.data).reshape(m.info.height,m.info.width);yy,xx=np.indices(a.shape);xy=np.c_[m.info.origin.position.x+(xx.ravel()+.5)*m.info.resolution,m.info.origin.position.y+(yy.ravel()+.5)*m.info.resolution];sp=xy@np.array([[c,s],[-s,c]])+sa[:2];sel=(np.abs(sp[:,0]-1)<.35)&(np.abs(sp[:,1]-3)<.35);v=a.ravel()[sel];report['costmaps'][key]={'frame':m.header.frame_id,'P1_cells':len(v),'max_cost':int(v.max()) if len(v) else None,'cells_ge99':int((v>=99).sum())}
 b.save(r/'P1_obstacle_audit.json',report);print(json.dumps({k:v for k,v in report.items() if k!='near_P1_points_site_xyz'}))
finally:n.destroy_node();rclpy.try_shutdown()
