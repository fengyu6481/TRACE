import json,time,shutil,baseline
r=baseline.session();p=baseline.ROOT/'trace_autonomy/trace_autonomy/image_processing.py';shutil.copyfile(p,r/'image_processing_before_diagnostics.py');s=p.read_text()
s=s.replace('self.last_health=0.','self.last_health=0.;self.depth_stats={"input":0,"published":0,"info_mismatch":0,"future":0,"stale":0,"max_input_gap":0.,"max_publish_gap":0.,"max_callback_duration":0.};self.depth_last_input=0.;self.depth_last_publish=0.')
s=s.replace('  self.depth.append(m)','''  begin=time.monotonic();self.depth_stats['input']+=1
  if self.depth_last_input:self.depth_stats['max_input_gap']=max(self.depth_stats['max_input_gap'],begin-self.depth_last_input)
  self.depth_last_input=begin
  self.depth.append(m)''')
s=s.replace('if self.info is None or m.width!=self.info.width or m.height!=self.info.height or m.header.frame_id!=self.info.header.frame_id:return',"if self.info is None or m.width!=self.info.width or m.height!=self.info.height or m.header.frame_id!=self.info.header.frame_id:self.depth_stats['info_mismatch']+=1;return")
s=s.replace('  if not 0<=self.get_clock().now().nanoseconds*1e-9-self.stamp(m)<.4:return',"  age=self.get_clock().now().nanoseconds*1e-9-self.stamp(m)\n  if not 0<=age<.4:self.depth_stats['future' if age<0 else 'stale']+=1;return")
s=s.replace('self.pi.publish(info);self.pd.publish(dep)', '''self.pi.publish(info);self.pd.publish(dep)
  ended=time.monotonic();self.depth_stats['published']+=1
  if self.depth_last_publish:self.depth_stats['max_publish_gap']=max(self.depth_stats['max_publish_gap'],ended-self.depth_last_publish)
  self.depth_last_publish=ended;self.depth_stats['max_callback_duration']=max(self.depth_stats['max_callback_duration'],ended-begin)''')
s=s.replace("pairs=self.count,stamp=now,","pairs=self.count,depth_diagnostics=self.depth_stats,stamp=now,")
compile(s,str(p),'exec');p.write_text(s)
h=json.loads(baseline.remote('cat '+json.loads((r/'manifest.json').read_text())['robot_runtime']+'/robot_health.json;'))
if h['last']['/trace/gate_state']['armed']:raise RuntimeError('must be disarmed')
baseline.end_group('image_processing');baseline.spawn('image_processing',['ros2','run','trace_autonomy','image_processing','--ros-args','-p','use_sim_time:=true'])
print('DEPTH_COUNTERS_ADDED_ONLY_IMAGE_PROCESSING_RESTARTED_ODOM_RETAINED')
