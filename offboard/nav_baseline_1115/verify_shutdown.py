import baseline,json,time
r=baseline.session();meta=json.loads((r/'manifest.json').read_text());rr=meta['robot_runtime']
code='''import rclpy,time,json
from std_srvs.srv import Trigger
rclpy.init();n=rclpy.create_node('direct_shutdown_verification');c=n.create_client(Trigger,'/trace/stop')
result={'available':c.wait_for_service(timeout_sec=2)}
if result['available']:
 f=c.call_async(Trigger.Request());rclpy.spin_until_future_complete(n,f,timeout_sec=3)
 result.update(success=f.result().success if f.done() else False,message=f.result().message if f.done() else 'timeout')
print(json.dumps(result));n.destroy_node();rclpy.try_shutdown()'''
response=baseline.remote_python(code,timeout=15);state=json.loads(baseline.remote('cat '+rr+'/robot_health.json;'))
result={'verified_at':time.time(),'direct_robot_stop':response,'last_robot_state':state,'hardware_processes':baseline.remote('ps -eo pid,args;')}
baseline.save(r/'shutdown_verification.json',result)
last=state['last'];print(json.dumps({'direct_stop':response,'last_state_stamp':state['stamp'],'gate':last.get('/trace/gate_state'),'driver':last.get('/trace/driver_cmd'),'motors':last.get('/ros_robot_controller/set_motor')}))
