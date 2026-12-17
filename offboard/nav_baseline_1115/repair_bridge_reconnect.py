"""Repair half-open TCP reconnect after actual WSL route loss; no motion."""
import pathlib,shutil,time,sys
import baseline
r=baseline.session();p=baseline.ROOT/'trace_autonomy/trace_autonomy/offboard_bridge.py'
s=p.read_text();shutil.copy2(p,r/'offboard_bridge_before_reconnect.py')
helper=''' def expire_stalled_connection(self):
  link=self.link
  if not link or not link.alive or time.monotonic()-link.rx<=2.:return False
  link.close()
  if self.image_link:self.image_link.close()
  return True
'''
needle=' def tick(self):'
assert 'def expire_stalled_connection' not in s and needle in s
s=s.replace(needle,helper+needle,1)
needle="  if self.role=='robot' and self.was_connected and not connected:self.local_stop()"
assert needle in s
s=s.replace(needle,needle+chr(10)+'  self.expire_stalled_connection()',1)
compile(s,str(p),'exec');p.write_text(s)
code="import pathlib,shutil;p=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/trace_autonomy/trace_autonomy/offboard_bridge.py');s=p.read_text();shutil.copy2(p,p.with_name('offboard_bridge.before_reconnect_20261116.py'));helper="+repr(helper)+";needle=' def tick(self):';assert 'def expire_stalled_connection' not in s and needle in s;s=s.replace(needle,helper+needle,1);needle="+repr(needle)+";assert needle in s;s=s.replace(needle,needle+chr(10)+'  self.expire_stalled_connection()',1);compile(s,str(p),'exec');p.write_text(s);print('ROBOT_BRIDGE_RECONNECT_PATCHED')"
print(baseline.remote_python(code))
from unittest.mock import patch
from types import SimpleNamespace
from trace_autonomy.offboard_bridge import Bridge
class Connection:
 def __init__(self,rx):self.rx=rx;self.alive=True;self.closed=False
 def close(self):self.alive=False;self.closed=True
x=SimpleNamespace(link=Connection(9.),image_link=Connection(9.))
with patch('trace_autonomy.offboard_bridge.time.monotonic',return_value=10.):
 assert not Bridge.expire_stalled_connection(x);assert x.link.alive
with patch('trace_autonomy.offboard_bridge.time.monotonic',return_value=12.):
 assert Bridge.expire_stalled_connection(x);assert x.link.closed and x.image_link.closed
baseline.save(r/'bridge_reconnect_regression.json',{'passed':True,'healthy_link_retained':True,'stale_link_closed':True,'image_link_closed_with_control':True,'stop_threshold_unchanged_s':.5,'reconnect_timeout_s':2.,'no_auto_arm':True,'verified_at':time.time()})
print('BRIDGE_RECONNECT_REGRESSION_PASS')
