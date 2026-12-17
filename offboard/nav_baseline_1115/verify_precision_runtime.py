import json,time,math,py_compile
import rclpy
from rcl_interfaces.srv import GetParameters
import baseline as b
rclpy.init();n=rclpy.create_node('verify_precision_runtime');c=n.create_client(GetParameters,'/controller_server/get_parameters')
try:
 if not c.wait_for_service(timeout_sec=5):raise RuntimeError('controller parameter service missing')
 names=['general_goal_checker.xy_goal_tolerance','general_goal_checker.yaw_goal_tolerance','FollowPath.rotate_to_heading_angular_vel','FollowPath.min_approach_linear_velocity']
 f=c.call_async(GetParameters.Request(names=names));end=time.monotonic()+5
 while not f.done() and time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.02)
 if not f.done():raise RuntimeError('parameter read timeout')
 values={k:v.double_value for k,v in zip(names,f.result().values)}
 expected=[.025,math.radians(2),.06,.01]
 if any(abs(values[k]-v)>1e-8 for k,v in zip(names,expected)):raise RuntimeError('precision configuration not active: '+str(values))
 for name in ('navigate','lab_scan_localization','replay_multiview_mapping','activate_precision_calibration','plan_observation_visit'):
  py_compile.compile(str(b.TOOLS/(name+'.py')),doraise=True)
 b.save(b.session()/'precision_runtime_verified.json',{'at':time.time(),'values':values,'passed':True});print(json.dumps(values))
finally:n.destroy_node();rclpy.try_shutdown()
