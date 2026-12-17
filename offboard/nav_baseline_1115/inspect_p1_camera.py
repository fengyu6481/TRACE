"""Read-only remote camera parameter and service inventory."""
import baseline as b,json,time
code='''import rclpy,json,time
from rcl_interfaces.srv import GetParameters
rclpy.init();n=rclpy.create_node('p1_camera_parameter_inspector')
end=time.monotonic()+2
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
services=[(s,t) for s,t in n.get_service_names_and_types() if 'depth_cam' in s]
names=['enable_depth','depth_registration','align_mode','enable_depth_scale','enable_laser','enable_ldp','enable_ir_auto_exposure','enable_soft_filter','soft_filter_speckle_size','depth_width','depth_height','enable_ir','min_depth','max_depth']
rows=[]
for name,types in services:
 if name.endswith('/get_parameters'):
  c=n.create_client(GetParameters,name)
  if not c.wait_for_service(timeout_sec=1):continue
  f=c.call_async(GetParameters.Request(names=names));rclpy.spin_until_future_complete(n,f,timeout_sec=4)
  if f.done() and f.result():rows.append(dict(service=name,parameters={k:dict(type=v.type,bool=v.bool_value,int=v.integer_value,double=v.double_value,string=v.string_value) for k,v in zip(names,f.result().values)}))
print(json.dumps(dict(services=services,parameters=rows)));n.destroy_node();rclpy.try_shutdown()
'''
result=json.loads(b.remote_python(code,timeout=20));result['at']=time.time();b.save(b.session()/'p1_camera_configuration.json',result);print(json.dumps(result))
