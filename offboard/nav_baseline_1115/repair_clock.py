"""Repair stale lifetime-minimum RTT clock sync; acquisition stamps stay untouched."""
import pathlib,subprocess,time,json
import baseline
root=baseline.ROOT;r=baseline.session();p=root/'trace_autonomy/trace_autonomy/offboard_bridge.py'
subprocess.run(['tar','-czf',str(r/'computer_before_clock_repair.tgz'),'-C',str(root),'trace_autonomy'],check=True)
s=p.read_text()
s=s.replace('self.lastping=0.','self.lastping=0.;self.clock_samples=deque();self.clock_epoch=None;self.clock_target=None;self.clock_last_mono=None;self.clock_sync_mono=0.;self.clock_last_output=None')
old='if rtt<self.clock_rtt:self.clock_rtt=rtt;self.clock_offset=offset'
new='''if 0<=rtt<.1:
    mono=time.monotonic();self.clock_samples.append((mono,rtt,offset))
    while self.clock_samples and mono-self.clock_samples[0][0]>10.:self.clock_samples.popleft()
    selected=min(self.clock_samples,key=lambda x:x[1]);self.clock_rtt=selected[1];self.clock_offset=selected[2]
    self.clock_target=t3+self.clock_offset-mono;self.clock_sync_mono=mono
    if self.clock_epoch is None:self.clock_epoch=self.clock_target;self.clock_last_mono=mono'''
if old not in s:raise RuntimeError('clock repair expected source not found')
s=s.replace(old,new)
s=s.replace('def robot_time(self):return time.time()+(self.clock_offset or 0.)', '''def robot_time(self):
  if self.role!='computer' or self.clock_epoch is None:return time.time()
  mono=time.monotonic();dt=max(0.,mono-self.clock_last_mono);self.clock_last_mono=mono
  # Slew at at most 1%: /clock remains monotonic even on OS wall-clock steps.
  delta=self.clock_target-self.clock_epoch;self.clock_epoch+=max(-.01*dt,min(.01*dt,delta))
  now=mono+self.clock_epoch
  if self.clock_last_output is not None:now=max(now,self.clock_last_output)
  self.clock_last_output=now;return now''')
s=s.replace('clock_rtt=self.clock_rtt if math.isfinite(self.clock_rtt) else None,role=', 'clock_rtt=self.clock_rtt if math.isfinite(self.clock_rtt) else None,clock_sync_age=time.monotonic()-self.clock_sync_mono if self.clock_sync_mono else None,clock_window_samples=len(self.clock_samples),role=')
p.write_text(s)
# The large point cloud has a reliable publisher. Keep the command gate's
# subscriber reliable as well; the existing depth freshness gate remains.
s=p.read_text().replace("self.create_subscription(PointCloud2,'/trace/depth/points',self.depth_received,self.q)","self.create_subscription(PointCloud2,'/trace/depth/points',self.depth_received,self.qdepth)")
p.write_text(s)
subprocess.run(['python3','-m','py_compile',str(p)],check=True)
baseline.save(r/'clock_repair.json',{'at':time.time(),'cause':'lifetime minimum RTT froze stale clock offset; depth negative age filtered','new_sync':'best RTT in trailing10 seconds; monotonic epoch with1percent slew','timestamps_rewritten':False,'freshness_thresholds_relaxed':False})
print('ROLLING_CLOCK_SYNC_REPAIRED')
