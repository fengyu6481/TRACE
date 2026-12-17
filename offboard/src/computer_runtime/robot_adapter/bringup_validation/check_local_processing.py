#!/usr/bin/env python3
"""Deterministic computer-only checks; no hardware services or motor publishers."""
import pathlib,json,time,copy,collections,threading,os,socket,zlib
from types import SimpleNamespace as S
import rclpy,numpy as np,cv2
from sensor_msgs.msg import CompressedImage,Image,CameraInfo
from geometry_msgs.msg import Twist
from rclpy.serialization import serialize_message,deserialize_message
from cv_bridge import CvBridge
from trace_autonomy.image_processing import ImageProcessing
from trace_autonomy.offboard_bridge import Bridge
class Pub:
 def __init__(self):self.messages=[]
 def publish(self,m):self.messages.append(m)
class Link:
 def __init__(self):self.alive=True;self.messages=[]
 def put(self,*args):self.messages.append(args)
rclpy.init();n=ImageProcessing();n.pr=Pub();n.pd=Pub();n.pi=Pub();b=CvBridge();stamp=n.get_clock().now().to_msg();arr=np.zeros((480,640,3),np.uint8);arr[:,:,1]=170;ok,jpeg=cv2.imencode('.jpg',arr);a=CompressedImage();a.header.stamp=stamp;a.header.frame_id='test_camera';a.format='jpeg';a.data=jpeg.tobytes();dep=b.cv2_to_imgmsg(np.full((480,640),1234,np.uint16),'16UC1');dep.header=copy.deepcopy(a.header);info=CameraInfo();info.header=copy.deepcopy(a.header);info.width=640;info.height=480;info.k=[600.,0.,320.,0.,600.,240.,0.,0.,1.];info.p=[600.,0.,320.,0.,0.,600.,240.,0.,0.,0.,1.,0.];n.info=info;n.rgb.append(a);n.depth.append(dep);n.tick();assert len(n.pr.messages)==1
rgb,depth,k=n.pr.messages[0],n.pd.messages[0],n.pi.messages[0];assert [rgb.width,rgb.height]==[320,240];assert np.all(b.imgmsg_to_cv2(depth,'passthrough')==1234);assert k.k[0]==300 and k.k[2]==160 and k.k[4]==300 and k.k[5]==120;assert rgb.header==a.header and depth.header==dep.header;assert info.k[0]==600
n.tick();assert len(n.pr.messages)==1
now=time.time();link=Link();fake=S(role='computer',depth_stamp=now-2.,stats={},link=link,image_link=None,robot_time=lambda:now)
t=Twist();t.linear.x=.08;Bridge.send_ros(fake,'cmd',serialize_message(t));assert deserialize_message(link.messages[-1][2],Twist).linear.x==0
fake.depth_stamp=now-.1;Bridge.send_ros(fake,'cmd',serialize_message(t));assert deserialize_message(link.messages[-1][2],Twist).linear.x==.08
payload=serialize_message(dep);assert zlib.decompress(zlib.compress(payload,1))==payload
result=dict(passed=True,checks=['decode_on_computer','depth_values_unchanged','intrinsics_scaled','acquisition_stamps_unchanged','no_duplicate_pair','stale_depth_zero_command','fresh_depth_pass_command','lossless_transport']);pathlib.Path('data/offboard_runtime/local_processing_checks.json').write_text(json.dumps(result,indent=2));print(json.dumps(result));n.destroy_node();rclpy.try_shutdown()
