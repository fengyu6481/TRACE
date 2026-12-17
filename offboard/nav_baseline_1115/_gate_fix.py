"""Apply the region-gate fix to one checkout of trace_autonomy. Idempotent.

1. region_geometry.segment_safe(): a pose that already sits inside the boundary band may still
   drive out of it (or along it). The old rule demanded the full margin at both endpoints, so a
   chassis parked 20 cm from the wall had every escape direction refused as well.
2. velocity_gate.arm(): arming asks only "is the chassis inside the field". The margin belongs
   to the motion being commanded, not to the licence to move.
"""
import pathlib
import sys

NEW_SEGMENT = '''def clearance(p,point):return min(distance(point,c,d) for c,d in edges(p))
def segment_safe(region,a,b,radius=None):
    p=polygon(region);r=region.get('robot_radius',.32) if radius is None else radius
    if not all(math.isfinite(v) for v in (*a,*b,r)) or r<=0:return False
    if not contains(p,a) or not contains(p,b):return False
    for c,d in edges(p):
        if intersects(a,b,c,d):return False
    # The margin is a forward guard, not a licence test. Demanding the full margin at both
    # endpoints fenced the chassis into the doorway corner: once it drifted 20.5 cm from the
    # wall, every escape direction was refused too, so arm() failed and the drive died at
    # region_boundary with the wheels at zero. Any motion that does not make the clearance
    # worse is legal; the reserve still applies to motions that move closer to the boundary.
    if clearance(p,b)>=clearance(p,a)-1e-9:return True
    return all(min(distance(a,c,d),distance(b,c,d),distance(c,a,b),distance(d,a,b))>=r-1e-9
               for c,d in edges(p))
'''

OLD_ARM = """                if not motion_safe(self.region(),pose.translation.x,pose.translation.y,0.,0.,0.):
                    raise ValueError('region_boundary')"""

NEW_ARM = """                # Arming asks one thing: the chassis is inside the field. The boundary margin
                # belongs to the motion being commanded in tick(), not to the licence to move;
                # applying it here deadlocked a chassis that was already parked inside the band.
                if not contains(polygon(self.region()),(pose.translation.x,pose.translation.y)):
                    raise ValueError('region_boundary')"""

root = pathlib.Path(sys.argv[1])
changes = []

geometry = root / 'region_geometry.py'
text = geometry.read_text()
if 'def clearance(p,point)' in text:
    changes.append('region_geometry: already patched')
else:
    head = text.index('def segment_safe(')
    tail = text.index('\ndef motion_safe(')
    geometry.write_text(text[:head] + NEW_SEGMENT + text[tail:])
    changes.append('region_geometry: segment_safe rewritten')

gate = root / 'velocity_gate.py'
text = gate.read_text()
if 'contains(polygon(self.region())' in text:
    changes.append('velocity_gate: already patched')
else:
    if OLD_ARM not in text:
        raise SystemExit('velocity_gate: arm block not found verbatim')
    text = text.replace('from .region_geometry import polygon, motion_safe',
                        'from .region_geometry import polygon, motion_safe, contains')
    text = text.replace(OLD_ARM, NEW_ARM)
    gate.write_text(text)
    changes.append('velocity_gate: arm() uses contains()')

for line in changes:
    print(line)
