"""Isolated synthetic regression: no robot devices or motion publishers."""
import json, os, pathlib, queue, socket, tempfile, threading, time, unittest
os.environ['ROS_DOMAIN_ID']='87'
import rclpy
import numpy as np
from sensor_msgs.msg import CameraInfo
from trace_autonomy.offboard_bridge import Bridge, Link
from trace_autonomy.image_processing import ImageProcessing
from optimize_depth_transport import validate_robot

class Sink:
 def __init__(self): self.messages=[]
 def publish(self,m): self.messages.append(m)

class TransportTests(unittest.TestCase):
 def bridge(self):
  b=Bridge.__new__(Bridge);b.role='robot';b.rpc={};b.inbox=queue.SimpleQueue()
  b.latest_ros={};b.inbox_lock=threading.Lock();b.replaced_ros=0
  return b
 def test_sensor_queue_bounded(self):
  b=self.bridge()
  for i in range(10000):
   for k in ('scan','depth'):b.on_packet({'kind':'ros','key':k},str(i).encode())
  self.assertEqual(len(b.latest_ros),2);self.assertTrue(b.inbox.empty())
  self.assertEqual(b.latest_ros['depth'][1],b'9999');self.assertEqual(b.replaced_ros,19998)
 def test_rpc_fifo(self):
  b=self.bridge()
  for i in range(5):b.on_packet({'kind':'rpc','id':i},b'')
  self.assertEqual([b.inbox.get()[0]['id'] for _ in range(5)],list(range(5)))
 def test_response_immediate(self):
  b=self.bridge();event=threading.Event();b.rpc['stop']={'event':event}
  b.on_packet({'kind':'response','id':'stop','success':True},b'')
  self.assertTrue(event.is_set());self.assertTrue(b.inbox.empty())
 def test_disconnect_closes_both_links(self):
  b=self.bridge()
  class C:
   alive=True;rx=time.monotonic()-3
   def close(self):self.alive=False
  b.link=C();b.image_link=C();self.assertTrue(b.expire_stalled_connection())
  self.assertFalse(b.link.alive);self.assertFalse(b.image_link.alive)
 def test_compressed_socket_roundtrip(self):
  a,b=socket.socketpair();got=[];event=threading.Event()
  def cb(h,p):got.append(p);event.set()
  tx=Link(a,lambda h,p:None);rx=Link(b,cb)
  try:
   payload=b'depth'*20000;tx.put('depth',{'kind':'ros','key':'depth'},payload,True)
   self.assertTrue(event.wait(2));self.assertEqual(got[0],payload)
  finally:tx.close();rx.close()
 def test_duplicate_transform_rejected(self):
  source="def send_ros(self):"+chr(10)+" raw=depth_stride2(raw)"+chr(10)+" m=deserialize_message(raw,Image)"
  with self.assertRaisesRegex(RuntimeError,'duplicate'):validate_robot(source)
 def test_repeat_validation_safe(self):
  source="def send_ros(self):"+chr(10)+" raw=depth_stride2(raw)"
  self.assertEqual(validate_robot(source),validate_robot(source))

class DepthTests(unittest.TestCase):
 @classmethod
 def setUpClass(cls):rclpy.init()
 @classmethod
 def tearDownClass(cls):rclpy.shutdown()
 def setUp(self):
  self.tmp=tempfile.TemporaryDirectory();os.environ['TRACE_RUNTIME_DIR']=self.tmp.name
  self.n=ImageProcessing();self.n.pd=Sink();self.n.pi=Sink()
  info=CameraInfo();info.width=640;info.height=480;info.header.frame_id='camera'
  info.k=[400.,0.,320.,0.,400.,240.,0.,0.,1.]
  info.p=[400.,0.,320.,0.,0.,400.,240.,0.,0.,0.,1.,0.];self.n.on_info(info)
 def tearDown(self):self.n.destroy_node();self.tmp.cleanup()
 def image(self,half=False,age=0.):
  h,w=(240,320) if half else (480,640);a=np.arange(h*w,dtype=np.uint16).reshape(h,w)
  m=self.n.bridge.cv2_to_imgmsg(a,'16UC1');m.header.frame_id='camera'
  stamp=self.n.get_clock().now().nanoseconds-int(age*1e9)
  m.header.stamp.sec=stamp//1000000000;m.header.stamp.nanosec=stamp%1000000000
  return m,a
 def test_full_resolution_once(self):
  m,a=self.image();self.n.on_depth(m);out=self.n.pd.messages[-1]
  self.assertEqual((out.width,out.height),(320,240))
  np.testing.assert_array_equal(self.n.bridge.imgmsg_to_cv2(out),a[::2,::2])
  self.assertEqual(out.header,m.header);self.assertEqual(self.n.pi.messages[-1].k[0],200.)
 def test_half_resolution_unchanged(self):
  m,a=self.image(True);self.n.on_depth(m);out=self.n.pd.messages[-1]
  self.assertEqual((out.width,out.height),(320,240))
  np.testing.assert_array_equal(self.n.bridge.imgmsg_to_cv2(out),a)
  self.assertEqual(self.n.pi.messages[-1].k[0],200.)
 def test_stale_rejected(self):
  m,a=self.image(age=1.);self.n.on_depth(m)
  self.assertFalse(self.n.pd.messages);self.assertEqual(self.n.depth_stats['stale'],1)
 def test_future_rejected(self):
  m,a=self.image(age=-1.);self.n.on_depth(m)
  self.assertFalse(self.n.pd.messages);self.assertEqual(self.n.depth_stats['future'],1)
 def test_health_without_pairs(self):
  self.n.health();d=json.loads((pathlib.Path(self.tmp.name)/'image_processing_health.json').read_text())
  self.assertEqual(d['pairs'],0);self.assertIsNone(d['seconds_since_depth_publish'])
 def test_depth_health_without_rgb(self):
  m,a=self.image(True);self.n.on_depth(m);self.n.health()
  d=json.loads((pathlib.Path(self.tmp.name)/'image_processing_health.json').read_text())
  self.assertEqual(d['pairs'],0);self.assertEqual(d['depth_diagnostics']['published'],1)

if __name__=='__main__':unittest.main(verbosity=2)

