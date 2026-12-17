import json,time
import baseline
code='''import json,time,numpy as np,rclpy
from sensor_msgs.msg import Imu
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer,TransformListener
rclpy.init();n=rclpy.create_node('baseline_stationary_gravity');tf=Buffer(node=n);tl=TransformListener(tf,n);rows=[];frames=[]
def cb(m):rows.append([m.linear_acceleration.x,m.linear_acceleration.y,m.linear_acceleration.z]);frames.append(m.header.frame_id)
n.create_subscription(Imu,'/ros_robot_controller/imu_raw',cb,qos_profile_sensor_data)
end=time.monotonic()+4
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.01)
gravity=np.median(np.array(rows),axis=0);t=tf.lookup_transform('base_footprint',frames[-1],rclpy.time.Time()).transform;q=t.rotation
rot=np.array([[1-2*q.y*q.y-2*q.z*q.z,2*q.x*q.y-2*q.z*q.w,2*q.x*q.z+2*q.y*q.w],[2*q.x*q.y+2*q.z*q.w,1-2*q.x*q.x-2*q.z*q.z,2*q.y*q.z-2*q.x*q.w],[2*q.x*q.z-2*q.y*q.w,2*q.y*q.z+2*q.x*q.w,1-2*q.x*q.x-2*q.y*q.y]])
g=rot@gravity;g/=np.linalg.norm(g)
print(json.dumps({'samples':len(rows),'frame':frames[-1],'median_acceleration_sensor':gravity.tolist(),'up_body':g.tolist(),'roll_pitch_deg':[float(np.rad2deg(np.arctan2(g[1],g[2]))),float(np.rad2deg(np.arctan2(-g[0],np.hypot(g[1],g[2]))))],'mount_quaternion':[q.x,q.y,q.z,q.w],'absolute_orientation_not_calibrated':True}))
n.destroy_node();rclpy.try_shutdown()
'''
x=json.loads(baseline.remote_python(code,timeout=20));baseline.save(baseline.session()/'gravity_diagnostic.json',x);print(json.dumps(x))
