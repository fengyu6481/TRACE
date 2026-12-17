"""Check the patched gate against the pose that deadlocked the last run."""
import json
import math
import sys

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/trace/trace_autonomy')
from trace_autonomy.region_geometry import (clearance, contains, motion_safe,
                                            polygon, segment_safe)

region = json.load(open('/home/ubuntu/ros2_ws/src/trace/autonomy_region.json'))
p = polygon(region)
start = (-0.191, -0.134)
print('robot_radius', region.get('robot_radius'), 'polygon', p)
print('clearance at stall pose %.3f' % clearance(p, start))
print('contains(start)', contains(p, start))

def arc(yaw, v=0.06, w=0.0, t=0.5):
    """Same constant-twist arc motion_safe integrates."""
    return (start[0] + v * t * math.cos(yaw) if abs(w) < 1e-9 else start[0] + v / w * (math.sin(yaw + w * t) - math.sin(yaw)))

cases = [
    ('into field  +x', 0.0, 0.06, 0.0, True),
    ('along wall  +y', math.pi / 2, 0.06, 0.0, True),
    ('into wall   -x', math.pi, 0.06, 0.0, False),
    ('rotate left', 0.0, 0.0, 0.15, True),
    ('standstill', 0.0, 0.0, 0.0, True),
]
for name, yaw, v, w, want in cases:
    got = motion_safe(region, start[0], start[1], yaw, v, w)
    print('%-16s v=%.2f w=%.2f -> %-5s expected %-5s %s'
          % (name, v, w, got, want, 'OK' if got == want else 'MISMATCH'))

far = (start[0] - 0.30, start[1])
print('outside pose inside polygon?', contains(p, far),
      '| segment from outside:', segment_safe(region, start, far, 0.225))
