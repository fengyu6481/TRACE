"""Read-only actual device status through camera services."""
import json,time
import baseline as b
code='''import rclpy,json
from orbbec_camera_msgs.srv import GetInt32,GetBool,GetDeviceInfo
from rosidl_runtime_py.convert import message_to_ordereddict
rclpy.init();n=rclpy.create_node('p1_device_state_reader');rows={}
for name,typ in [('get_depth_exposure',GetInt32),('get_depth_gain',GetInt32),('get_ldp_status',GetBool),('get_device_info',GetDeviceInfo)]:
 c=n.create_client(typ,'/depth_cam/'+name)
 if not c.wait_for_service(timeout_sec=1):rows[name]={'error':'unavailable'};continue
 f=c.call_async(typ.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=3)
 rows[name]=message_to_ordereddict(f.result()) if f.done() and f.result() else {'error':'timeout'}
print(json.dumps(rows));n.destroy_node();rclpy.try_shutdown()
'''
result=json.loads(b.remote_python(code,timeout=20));result['at']=time.time();b.save(b.session()/'p1_camera_device_state.json',result);print(json.dumps(result))
