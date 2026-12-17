import json,math,time
import numpy as np,cv2,rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from sensor_msgs.msg import LaserScan,CompressedImage
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer,TransformListener
import baseline as b
rclpy.init();n=rclpy.create_node('classroom_static_snapshot',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();tl=TransformListener(tf,n);latest={}
subs=[n.create_subscription(LaserScan,'/scan_raw',lambda m:latest.update(scan=m),qos_profile_sensor_data),n.create_subscription(CompressedImage,'/trace/capture/rgb/compressed',lambda m:latest.update(rgb=m),qos_profile_sensor_data),n.create_subscription(OccupancyGrid,'/map',lambda m:latest.update(map=m),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))]
end=time.monotonic()+7
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.03)
out=b.session()/('snapshot_'+time.strftime('%H%M%S'));out.mkdir()
if 'rgb' in latest:(out/'camera.jpg').write_bytes(bytes(latest['rgb'].data))
if 'scan' not in latest:raise RuntimeError('no scan')
m=latest['scan'];t=tf.lookup_transform('odom',m.header.frame_id,rclpy.time.Time()).transform;q=t.rotation;yaw=2*math.atan2(q.z,q.w)
rr=np.array(m.ranges);aa=m.angle_min+np.arange(len(rr))*m.angle_increment+yaw;good=np.isfinite(rr)&(rr>=m.range_min)&(rr<=min(m.range_max,12.))
pts=np.column_stack((t.translation.x+rr[good]*np.cos(aa[good]),t.translation.y+rr[good]*np.sin(aa[good])))
b.save(out/'scan_odom.json',dict(stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,points=pts.tolist(),sensor_transform=[t.translation.x,t.translation.y,yaw]))
im=np.full((950,1500,3),255,np.uint8)
def pixel(x,y):return round((x+3)*100),round((6-y)*100)
for x in np.arange(-3,12,.5):
    cv2.line(im,pixel(x,-3),pixel(x,6),(225,225,225),1)
    cv2.putText(im,str(x),pixel(x,-.15),0,.35,(100,100,100),1)
for y in np.arange(-3,6,.5):
    cv2.line(im,pixel(-3,y),pixel(12,y),(225,225,225),1)
    cv2.putText(im,str(y),pixel(-.25,y),0,.35,(100,100,100),1)
for x,y in pts:cv2.circle(im,pixel(x,y),2,(180,70,0),-1)
cv2.circle(im,pixel(0,0),30,(0,0,255),2);cv2.arrowedLine(im,pixel(0,0),pixel(.6,0),(0,0,255),2)
cv2.putText(im,'Live LiDAR; x=right along passage; y=toward lectern/front wall; metres',(20,30),0,.65,(0,0,0),1)
cv2.imwrite(str(out/'scan.png'),im)
if 'map' in latest:
    g=latest['map'];b.save(out/'grid.json',dict(width=g.info.width,height=g.info.height,resolution=g.info.resolution,origin=[g.info.origin.position.x,g.info.origin.position.y],data=list(g.data)))
print('SNAPSHOT',out,flush=True)
n.destroy_node();rclpy.try_shutdown()
