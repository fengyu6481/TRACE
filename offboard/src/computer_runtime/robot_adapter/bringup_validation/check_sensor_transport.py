#!/usr/bin/env python3
import rclpy,time,json,pathlib,numpy as np,collections
from sensor_msgs.msg import Image,CompressedImage,LaserScan
from std_msgs.msg import String
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
from rclpy.parameter import Parameter
rclpy.init();n=rclpy.create_node('trace_transport_final_check',parameter_overrides=[Parameter('use_sim_time',value=True)]);rows=collections.defaultdict(list);gate=[]
def cb(k,m):rows[k].append([time.monotonic(),n.get_clock().now().nanoseconds*1e-9-m.header.stamp.sec-m.header.stamp.nanosec*1e-9])
subs=[n.create_subscription(t,topic,lambda m,k=k:cb(k,m),QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE) if k=='depth_capture' else qos_profile_sensor_data) for k,t,topic in [('scan',LaserScan,'/scan_raw'),('rgb_capture',CompressedImage,'/trace/capture/rgb/compressed'),('depth_capture',Image,'/trace/capture/depth/image_raw'),('rgb_processed',Image,'/trace/rgb/image_raw'),('depth_processed',Image,'/trace/depth/image_raw')]];subs.append(n.create_subscription(String,'/trace/gate_state',lambda m:gate.append(json.loads(m.data)),qos_profile_sensor_data));start=time.monotonic()
while time.monotonic()-start<15:rclpy.spin_once(n,timeout_sec=.01)
result={k:dict(count=len(v),hz=len(v)/(time.monotonic()-start),age_p50=float(np.median(np.array(v)[:,1])),age_p95=float(np.percentile(np.array(v)[:,1],95)),max_gap=float(np.max(np.diff(np.array(v)[:,0]))) if len(v)>1 else None) for k,v in rows.items()};result['gate']=gate[-1] if gate else None;result['all_required_topics']=all(k in rows for k in ['scan','rgb_capture','depth_capture','rgb_processed','depth_processed']);pathlib.Path('data/offboard_runtime/transport_final.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));n.destroy_node();rclpy.try_shutdown()
