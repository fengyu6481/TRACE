"""Let the gate release a chassis that is already inside the boundary band.

Idempotent: patch both the WSL copy and the container copy of trace_autonomy.
"""
import pathlib

ROOT = pathlib.Path('/home/ubuntu/ros2_ws/src/trace/trace_autonomy/trace_autonomy')

CLEARANCE = '''def clearance(p,point):return min(distance(point,c,d) for c,d in edges(p))
def segment_safe(region,a,b,radius=None):'''

OLD_LOOP = ''' if not contains(p,a) or not contains(p,b):return False
 for c,d in edges(p):
  if intersects(a,b,c,d):return False
  if min(distance(a,c,d),distance(b,c,d),distance(c,a,b),distance(d,a,b))<r-1e-9:return False
 return True'''

NEW_LOOP = ''' if not contains(p,a) or not contains(p,b):return False
 # A pose already inside the band may always move out of it. Requiring the margin on both
 # endpoints fenced the chassis into the doorway corner: it could not arm, and could not
 # drive inward either, so the rule turned a safety limit into a deadlock.
 escaping=clearance(p,b)>clearance(p,a)+1e-6
 for c,d in edges(p):
  if intersects(a,b,c,d):return False
  if min(distance(a,c,d),distance(b,c,d),distance(c,a,b),distance(d,a,b))<r-1e-9 and not escaping:return False
 return True'''

OLD_ARM = '''                if not motion_safe(self.region(),pose.translation.x,pose.translation.y,0.,0.,0.):
                    raise ValueError('region_boundary')'''

NEW_ARM = '''                # Arming asks only that the chassis is inside the field. Whether a particular
                # command is safe is decided per tick by motion_safe, which also allows the
                # mover that reduces a boundary violation instead of freezing in place.
                if not contains(polygon(self.region()),(pose.translation.x,pose.translation.y)):
                    raise ValueError('region_boundary')'''

geometry = ROOT / 'region_geometry.py'
text = geometry.read_text()
if 'def clearance(' not in text:
    assert text.count('def segment_safe(region,a,b,radius=None):') == 1
    text = text.replace('def segment_safe(region,a,b,radius=None):', CLEARANCE)
    assert text.count(OLD_LOOP) == 1
    text = text.replace(OLD_LOOP, NEW_LOOP)
    geometry.write_text(text)
    print('geometry patched', geometry)
else:
    print('geometry already patched', geometry)

gate = ROOT / 'velocity_gate.py'
text = gate.read_text()
if 'motion_safe(self.region()' in text:
    if 'contains' not in text.split('\n')[1]:
        text = text.replace('from .region_geometry import polygon, motion_safe',
                            'from .region_geometry import polygon, motion_safe, contains')
    assert text.count(OLD_ARM) == 1
    text = text.replace(OLD_ARM, NEW_ARM)
    gate.write_text(text)
    print('gate patched', gate)
else:
    print('gate already patched', gate)

import py_compile
for f in (geometry, gate):
    py_compile.compile(str(f), doraise=True)
print('COMPILED_OK')
