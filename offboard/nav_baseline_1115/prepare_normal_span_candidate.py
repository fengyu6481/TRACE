import baseline
r=baseline.session();s=(baseline.ROOT/'trace_autonomy/trace_autonomy/line_odometry.py').read_text()
needle='from .scan_matching import LineReference,compose,relative,measured_twist'
extra='''
class AdaptiveLineReference(LineReference):
 def __init__(self,points,valid):
  from scipy.spatial import cKDTree
  points=np.asarray(points,float);valid=np.asarray(valid,bool);normals=np.zeros_like(points);chosen=np.zeros(len(points),bool)
  for span in (2,3,4):
   delta=np.roll(points,-span,axis=0)-np.roll(points,span,axis=0);norm=np.linalg.norm(delta,axis=1)
   continuous=valid.copy()
   for k in range(-span,span+1):continuous &= np.roll(valid,k)
   good=continuous&(norm>.03)&(norm<.30)&~chosen
   normals[good]=np.column_stack((-delta[good,1],delta[good,0]))/norm[good,None];chosen |= good
  if int(chosen.sum())<120:raise ValueError('reference_geometry_insufficient')
  self.points=points[chosen];self.normals=normals[chosen];self.tree=cKDTree(self.points)
LineReference=AdaptiveLineReference
'''
if needle not in s:raise RuntimeError('import mismatch')
s=s.replace(needle,needle+extra);compile(s,'candidate','exec');(r/'line_odometry_normal_span_candidate.py').write_text(s);print('ADAPTIVE_NORMAL_SPAN_2_TO_4_WITH_SAME_3CM_BASELINE')
