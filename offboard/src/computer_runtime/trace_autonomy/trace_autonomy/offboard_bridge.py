"""ROS2 CDR bridge over an SSH-forwarded loopback TCP stream.
Every sample retains its acquisition timestamp. Queues keep latest per topic.
No connection automatically arms motors; motion RPCs require explicit caller.
"""
import argparse,json,socket,struct,threading,time,zlib,queue,pathlib,os,uuid,math
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from rclpy.serialization import serialize_message,deserialize_message
from sensor_msgs.msg import LaserScan,Image,CameraInfo,CompressedImage,PointCloud2
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from std_srvs.srv import SetBool,Trigger
from rosgraph_msgs.msg import Clock
TYPES={'scan':LaserScan,'rgb':CompressedImage,'depth':Image,'info':CameraInfo,'static':TFMessage,'camera_tf':TFMessage,'odom':Odometry,'cmd':Twist,'gate':String}
TOPICS={'scan':'/scan_raw','rgb':'/trace/capture/rgb/compressed','depth':'/trace/capture/depth/image_raw','info':'/trace/capture/rgb/camera_info','static':'/tf_static','camera_tf':'/tf','odom':'/trace/offboard/odom','cmd':'/trace/cmd_requested','gate':'/trace/gate_state'}

def packet(header,payload=b''):
 h=json.dumps(header,separators=(',',':')).encode();return struct.pack('!II',len(h),len(payload))+h+payload

def exact(sock,n):
 a=bytearray()
 while len(a)<n:
  b=sock.recv(n-len(a))
  if not b:raise ConnectionError('peer closed')
  a.extend(b)
 return bytes(a)

class Link:
 def __init__(self,sock,callback):
  self.sock=sock;self.callback=callback;self.alive=True;self.latest={};self.lock=threading.Lock();self.event=threading.Event();self.rx=time.monotonic();self.sent=0;self.received=0
  for f in (self.read,self.write):threading.Thread(target=f,daemon=True).start()
 def put(self,key,header,payload=b'',compress=False):
  with self.lock:self.latest[key]=(header,payload,compress)
  self.event.set()
 def close(self):
  self.alive=False;self.event.set()
  try:self.sock.shutdown(socket.SHUT_RDWR)
  except OSError:pass
  self.sock.close()
 def read(self):
  try:
   while self.alive:
    hs,ps=struct.unpack('!II',exact(self.sock,8))
    if hs>8192 or ps>8000000:raise ValueError('invalid packet size')
    h=json.loads(exact(self.sock,hs));p=exact(self.sock,ps);self.rx=time.monotonic();self.received+=hs+ps+8
    if h.get('z'):p=zlib.decompress(p)
    self.callback(h,p)
  except Exception as e:print('LINK_READ_STOP',str(e),flush=True)
  finally:self.close()
 def write(self):
  try:
   while self.alive:
    self.event.wait(.1);self.event.clear()
    with self.lock:a=list(self.latest.values());self.latest.clear()
    for h,p,compress in sorted(a,key=lambda x:0 if x[0].get('kind') in ('rpc','response','heartbeat') or x[0].get('key') in ('cmd','odom') else 1):
     if compress and p:p=zlib.compress(p,1);h=dict(h,z=True)
     b=packet(h,p);self.sock.sendall(b);self.sent+=len(b)
  except Exception as e:print('LINK_WRITE_STOP',str(e),flush=True)
  finally:self.close()

class Bridge(Node):
 def __init__(self,role,port):
  super().__init__('trace_'+role+'_bridge');self.role=role;self.port=port;self.link=None;self.image_link=None;self.inbox=queue.SimpleQueue();self.rpc={};self.last_capture={};self.depth_stamp=0.;self.counter=0;self.lastbeat=0.;self.last_command=0.;self.command_expired=False;self.connected_since=0.;self.was_connected=False;self.pubs={};self.subs=[];self.static={};self.io=ReentrantCallbackGroup();self.stats={};self.clock_offset=None;self.clock_rtt=float("inf");self.lastping=0.
  self.q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
  self.qdepth=QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE)
  self.qtf=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE)
  self.qstatic=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.zero=self.create_publisher(Twist,'/trace/cmd_requested',1) if role=='robot' else None
  if role=='computer':self.clockpub=self.create_publisher(Clock,'/clock',10)
  if role=='robot':
   self.stopclient=self.create_client(Trigger,'/trace/stop',callback_group=self.io);self.armclient=self.create_client(SetBool,'/trace/arm',callback_group=self.io)
   for key in ('scan','rgb','depth','info','static','camera_tf','gate'):self.subscribe(key)
   self.pubs['odom']=self.create_publisher(Odometry,TOPICS['odom'],self.q);self.pubs['cmd']=self.zero
  else:
   for key in ('scan','rgb','depth','info','static','camera_tf','gate'):self.pubs[key]=self.create_publisher(TYPES[key],TOPICS[key],self.qstatic if key=='static' else self.qtf if key=='camera_tf' else self.qdepth if key=='depth' else self.q)
   for key in ('odom','cmd'):self.subscribe(key)
   self.create_subscription(PointCloud2,'/trace/depth/points',self.depth_received,self.q)
   self.create_service(SetBool,'/trace/arm',self.arm,callback_group=self.io);self.create_service(Trigger,'/trace/stop',self.stop,callback_group=self.io)
  self.create_timer(.02,self.tick);self.create_timer(2.,self.health)
  threading.Thread(target=self.connect,daemon=True).start()
  threading.Thread(target=lambda:self.connect(images=True),daemon=True).start()
 def subscribe(self,key):
  topic='/trace/odom_checked' if key=='odom' else TOPICS[key]
  if self.role=='robot' and key in ('rgb','depth','info'):topic={'rgb':'/depth_cam/rgb/image_native/compressed','depth':'/depth_cam/depth/image_raw','info':'/depth_cam/rgb/camera_info'}[key]
  self.subs.append(self.create_subscription(TYPES[key],topic,lambda m,k=key:self.send_ros(k,m),self.qstatic if key=='static' else self.q,raw=True))
 def depth_received(self,m):
  self.depth_stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 def send_ros(self,key,raw):
  if self.role=='computer' and key=='cmd':
   age=self.robot_time()-self.depth_stamp
   if not 0<=age<.5:raw=serialize_message(Twist())
  self.stats[key]=self.stats.get(key,0)+1
  if self.role=='robot' and key in ('rgb','depth','info'):
   if not self.image_link or not self.image_link.alive:return
   if time.monotonic()-self.last_capture.get(key,0)<.07:return
   self.last_capture[key]=time.monotonic()
  if key in ('static','camera_tf'):
   m=deserialize_message(raw,TFMessage)
   if key=='camera_tf':
    m.transforms=[t for t in m.transforms if t.child_frame_id.startswith('depth_cam')]
    if not m.transforms:return
   else:
    for t in m.transforms:self.static[t.child_frame_id]=t
    m.transforms=list(self.static.values())
   raw=serialize_message(m)
  link=self.image_link if key in ('rgb','depth','info') else self.link
  if link and link.alive:link.put(key,dict(kind='ros',key=key,sent=self.robot_time()),bytes(raw),key=='depth')
 def on_packet(self,h,p):
  if h.get('kind')=='ping' and self.role=='robot':
   received=time.time()
   if self.link:self.link.put('pong',dict(kind='pong',t0=h['t0'],t1=received,t2=time.time()))
   return
  if h.get('kind')=='pong' and self.role=='computer':
   t3=time.time();rtt=(t3-h['t0'])-(h['t2']-h['t1']);offset=((h['t1']-h['t0'])+(h['t2']-t3))/2
   if rtt<self.clock_rtt:self.clock_rtt=rtt;self.clock_offset=offset
   return
  if h.get('kind')=='response':
   wait=self.rpc.get(h['id'])
   if wait:wait['result']=h;wait['event'].set()
  else:self.inbox.put((h,p))
 def connect(self,images=False):
  port=self.port+(1 if images else 0);listener=None
  if self.role=='robot':
   listener=socket.socket();listener.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1);listener.bind(('127.0.0.1',port));listener.listen(1)
  while rclpy.ok():
   try:
    s,_=listener.accept() if listener else (socket.create_connection(('127.0.0.1',port),timeout=5),None)
    s.settimeout(None);s.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
    active=Link(s,self.on_packet)
    if images:self.image_link=active
    else:self.link=active
    self.connected_since=time.monotonic();print('LINK_CONNECTED',self.role,images,flush=True)
    if self.static and not images:active.put('static',dict(kind='ros',key='static',sent=time.time()),serialize_message(TFMessage(transforms=list(self.static.values()))))
    while active.alive and rclpy.ok():time.sleep(.1)
   except Exception as e:print('LINK_CONNECT_WAIT',str(e),flush=True);time.sleep(1)
 def robot_time(self):return time.time()+(self.clock_offset or 0.)
 def local_stop(self):
  self.zero.publish(Twist())
  if self.stopclient.service_is_ready():self.stopclient.call_async(Trigger.Request())
 def tick(self):
  link=self.link
  if self.role=='computer' and self.clock_offset is not None:
   c=Clock();now=self.robot_time();c.clock.sec=int(now);c.clock.nanosec=int((now-int(now))*1e9);self.clockpub.publish(c)
  if self.role=='computer' and link and link.alive and time.monotonic()-self.lastping>.5:
   self.lastping=time.monotonic();link.put('ping',dict(kind='ping',t0=time.time()))
  connected=bool(link and link.alive and time.monotonic()-link.rx<.5)
  if self.role=='robot' and self.was_connected and not connected:self.local_stop()
  if self.role=='robot' and self.last_command and time.monotonic()-self.last_command>.3 and not self.command_expired:
   self.command_expired=True;self.local_stop()
  self.was_connected=connected
  if link and link.alive and time.monotonic()-self.lastbeat>=.1:
   self.lastbeat=time.monotonic();link.put('heartbeat',dict(kind='heartbeat',sent=time.time()))
  for _ in range(100):
   try:h,p=self.inbox.get_nowait()
   except queue.Empty:break
   kind=h.get('kind')
   if kind=='ros':
    key=h['key'];age=abs(time.time()-h.get('sent',0))
    if self.role=='robot' and key in ('cmd','odom') and age>.3:
     if key=='cmd':self.local_stop()
     continue
    if key not in self.pubs:continue
    if self.role=='robot' and key=='cmd':
     if not connected:self.local_stop();continue
     self.last_command=time.monotonic();self.command_expired=False
    self.pubs[key].publish(p)
   elif kind=='rpc' and self.role=='robot':
    name=h.get('service');allowed=connected and abs(time.time()-h.get('sent',0))<.5
    if not allowed:self.respond(h['id'],False,'link stale');continue
    c=self.armclient if name=='arm' else self.stopclient;req=SetBool.Request(data=bool(h.get('data'))) if name=='arm' else Trigger.Request()
    if not c.service_is_ready():self.respond(h['id'],False,'robot service unavailable');continue
    f=c.call_async(req);f.add_done_callback(lambda f,identity=h['id']:self.respond(identity,f.result().success,f.result().message))
 def respond(self,identity,success,message):
  if self.link and self.link.alive:self.link.put(identity,dict(kind='response',id=identity,success=success,message=message))
 def request(self,service,data=False):
  if not self.link or not self.link.alive:return False,'link unavailable'
  identity=uuid.uuid4().hex;wait={'event':threading.Event()};self.rpc[identity]=wait
  self.link.put(identity,dict(kind='rpc',id=identity,service=service,data=data,sent=self.robot_time()))
  ok=wait['event'].wait(3);self.rpc.pop(identity,None)
  return (wait['result']['success'],wait['result']['message']) if ok else (False,'robot acknowledgment timeout')
 def arm(self,req,res):res.success,res.message=self.request('arm',req.data);return res
 def stop(self,req,res):res.success,res.message=self.request('stop');return res
 def health(self):
  link=self.link;d=dict(image_connected=bool(self.image_link and self.image_link.alive),image_tx=self.image_link.sent if self.image_link else 0,image_rx=self.image_link.received if self.image_link else 0,topic_counts=self.stats,clock_offset=self.clock_offset,clock_rtt=self.clock_rtt,role=self.role,stamp=time.time(),connected=bool(link and link.alive),rx_age=time.monotonic()-link.rx if link else None,tx_bytes=link.sent if link else 0,rx_bytes=link.received if link else 0)
  root=pathlib.Path(os.environ.get('TRACE_RUNTIME_DIR','/tmp'));root.mkdir(parents=True,exist_ok=True);(root/(self.role+'_bridge_health.json')).write_text(json.dumps(d));print('BRIDGE_HEALTH',json.dumps(d),flush=True)
def main():
 parser=argparse.ArgumentParser();parser.add_argument('--role',choices=['robot','computer'],required=True);parser.add_argument('--port',type=int,default=8765);args=parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
 rclpy.init();n=Bridge(args.role,args.port);ex=MultiThreadedExecutor(num_threads=3);ex.add_node(n)
 try:ex.spin()
 finally:
  if args.role=='robot':n.local_stop()
  if n.link:n.link.close()
  if n.image_link:n.image_link.close()
  ex.shutdown();n.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
