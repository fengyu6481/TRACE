"""Stationary prior-assisted scan localization against the saved map, no control."""
import argparse,json,math,time,pathlib
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.optimize import differential_evolution,least_squares
import rclpy,cv2
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan,CompressedImage
from tf2_ros import Buffer,TransformListener
import baseline as b
from global_scan_search import fixed_pose_support, qualify_cluttered_global, qualify_far_structure, search, wrap

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--mode',choices=['global','local'],default='global')
parser.add_argument('--reference-manifest')
parser.add_argument('--prior',type=float,nargs=3)
parser.add_argument('--search-radius',type=float,nargs=3,default=[.6,.6,.5])
parser.add_argument('--output-prefix',default='scan_map_localization')
parser.add_argument('--ignore-target-disk',type=float,nargs=3,metavar=('BASE_X','BASE_Y','RADIUS'),
                    help='Ignore a physically identified foreground target in the parked localization fit only')
parser.add_argument('--capture-odometry-seed',action='store_true',
                    help='Fit the map while odometry is offline and save fresh raw reference scans')
parser.add_argument('--relaxed-search-match', action='store_true')
args=parser.parse_args()
if args.relaxed_search_match and (args.mode != 'local' or args.prior is None or args.capture_odometry_seed):
 parser.error('--relaxed-search-match requires a local pose prior')
if args.ignore_target_disk is not None:
 if args.mode!='local' or not all(math.isfinite(x) for x in args.ignore_target_disk) or args.ignore_target_disk[2]<=0:
  parser.error('--ignore-target-disk requires local mode and a finite base-frame disk with positive radius')
if not all(c.isalnum() or c in '_-' for c in args.output_prefix):raise ValueError('invalid output prefix')

r=b.session();meta=json.loads((r/'manifest.json').read_text());reference=pathlib.Path(args.reference_manifest or meta['reference_manifest']);mm=json.loads(reference.read_text())
mp=reference.parent
def require_parked():
 query="import json,pathlib,time; h=json.loads(pathlib.Path("+repr(meta['robot_runtime']+'/robot_health.json')+").read_text()); print(json.dumps(dict(now=time.time(),health=h)))"
 state=json.loads(b.remote_python(query));h=state['health'];last=h['last'];gate=last['/trace/gate_state'];motors=last['/ros_robot_controller/set_motor'];cmd=last['/trace/driver_cmd']
 if not 0<=state['now']-h['stamp']<3 or not all(0<=h['stamp']-x['time']<2 for x in (gate,motors,cmd)) or gate['armed'] or len(motors['motor_rps'])!=4 or any(v!=0 for _,v in motors['motor_rps']) or any(cmd[k]!=0 for k in ('linear_x','linear_y','angular_z')):
  raise RuntimeError('fresh disarmed zero-command evidence required')
require_parked()
rclpy.init();n=rclpy.create_node('laboratory_stationary_map_fit',parameter_overrides=[Parameter('use_sim_time',value=True)])
tf=Buffer();listener=TransformListener(tf,n);scans=[];images=[]
subs=[n.create_subscription(LaserScan,'/scan_raw',scans.append,qos_profile_sensor_data),
    n.create_subscription(CompressedImage,'/trace/capture/rgb/compressed',images.append,qos_profile_sensor_data)]
try:
 start=time.monotonic()
 while time.monotonic()<start+10:
  rclpy.spin_once(n,timeout_sec=.02)
  if time.monotonic()>=start+6 and len(scans)>=30:
   latest=scans[-1].header.stamp
   if 0<=n.get_clock().now().nanoseconds*1e-9-(latest.sec+latest.nanosec*1e-9)<.5:break
 now=n.get_clock().now().nanoseconds*1e-9
 stamps_all=[m.header.stamp.sec+m.header.stamp.nanosec*1e-9 for m in scans]
 if len(scans)<30:raise RuntimeError('too few current scans')
 if len(set(stamps_all))<30 or not 0<=now-max(stamps_all)<.5:raise RuntimeError('scan stream not fresh')
 t=tf.lookup_transform('base_footprint',scans[-1].header.frame_id,rclpy.time.Time()).transform;q=t.rotation
 rot=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()[:2,:2];tr=np.array([t.translation.x,t.translation.y])
 clouds=[];stamps=[];target_points_excluded=[];seed_scans=[]
 for m in scans[::max(1,len(scans)//12)]:
  rr=np.array(m.ranges);aa=m.angle_min+np.arange(len(rr))*m.angle_increment
  if args.capture_odometry_seed:
   seed_valid=np.isfinite(rr)&(rr>=max(.3,m.range_min))&(rr<=min(m.range_max,8.))
   seed_rr=np.where(seed_valid,rr,0.)
   seed_points=np.c_[seed_rr*np.cos(aa),seed_rr*np.sin(aa)]@rot.T+tr
   seed_scans.append((seed_points,seed_valid))
  valid=np.isfinite(rr)&(rr>=max(.3,m.range_min))&(rr<=min(m.range_max,8.));rr=rr[valid];aa=aa[valid]
  p=np.c_[rr*np.cos(aa),rr*np.sin(aa)]@rot.T+tr
  if args.ignore_target_disk is not None:
   x,y,radius=args.ignore_target_disk
   keep=np.hypot(p[:,0]-x,p[:,1]-y)>radius
   target_points_excluded.append(int(np.count_nonzero(~keep)))
   p,rr=p[keep],rr[keep]
  clouds.append((p,rr));stamps.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9)
 odom=None
 if not args.capture_odometry_seed:
  latest_odom=tf.lookup_transform('odom','base_footprint',rclpy.time.Time()).transform
  odom=[latest_odom.translation.x,latest_odom.translation.y,2*math.atan2(latest_odom.rotation.z,latest_odom.rotation.w)]
 if images:(r/'current_camera.jpg').write_bytes(bytes(images[-1].data))
finally:n.destroy_node();rclpy.try_shutdown()
g=json.loads((mp/'raw_grid.json').read_text());a=np.array(g['data']).reshape(g['height'],g['width']);yy,xx=np.where(a>=65)
tree=cKDTree(np.c_[g['origin'][0]+(xx+.5)*g['resolution'],g['origin'][1]+(yy+.5)*g['resolution']])
prior=np.array(args.prior or meta['initial_map_pose_prior']);bounds=[(p-rad,p+rad) for p,rad in zip(prior,args.search_radius)]
def world(p,pose):
 c,s=math.cos(pose[2]),math.sin(pose[2]);return p@np.array([[c,s],[-s,c]])+pose[:2]
results={}
# Measured scene clutter, not fit quality, sets the ceiling on ray agreement:
# 2026-11-27 at P3A 311/368 returns (84.5%) land within 10 cm of the map while
# the fit repeats to 5 mm over 12 scans. Outliers are objects absent from the
# reference map, so the bar is the explained-return ratio this scene sustains.
AGREEMENT_MIN=.78 if args.relaxed_search_match else .85
FIXED_AGREEMENT_MIN=.78 if args.relaxed_search_match else .87
ranges = (8.,) if args.capture_odometry_seed else (
    (2.5,3.,4.,8.) if args.ignore_target_disk is not None else (4.,8.))
for maxrange in ranges:
 p,rr=clouds[len(clouds)//2];p=p[rr<=maxrange]
 if len(p)<100:results[str(maxrange)]=dict(passed=False,rays=len(p));continue
 def score(pose):return float(np.mean(np.minimum(tree.query(world(p,pose))[0],.20)**2))
 candidates=[]
 if args.mode=='global':
  candidates=search(g,p,tree)
 else:
  for seed in (12,42):
   fit=differential_evolution(score,bounds,popsize=12,maxiter=75,tol=1e-7,seed=seed,polish=True)
   candidates.append((fit.fun,fit.x))
 if not candidates:
  results[str(maxrange)]=dict(passed=False,rays=len(p),reason='no_free_space_hypothesis');continue
 candidates.sort(key=lambda x:x[0]);pose=candidates[0][1];holdout=[]
 for index,(cloud,rr) in enumerate(clouds):
  if index==len(clouds)//2:continue
  cloud=cloud[rr<=maxrange]
  # Returns from people or moved objects can be metres from a static surface.
  # Saturate those non-correspondences, as in the coarse search objective,
  # rather than allowing their residual gradients to move a parked pose.
  fit=least_squares(lambda x:np.minimum(tree.query(world(cloud,x))[0],.15),pose,
      bounds=(pose-[.06,.06,.08],pose+[.06,.06,.08]),loss='soft_l1',f_scale=.03,max_nfev=100)
  d=tree.query(world(cloud,fit.x))[0]
  holdout.append(dict(pose=fit.x.tolist(),rays=len(cloud),p50=float(np.median(d)),p95=float(np.percentile(d,95)),fraction_within10cm=float(np.mean(d<=.1))))
 poses=np.array([x['pose'] for x in holdout]);pp=np.ptp(poses,axis=0);median=np.median(poses,axis=0)
 median[2]=wrap(median[2])
 d=tree.query(world(p,median))[0];agreement=float(np.mean(d<=.1))
 gap=float(candidates[1][0]-candidates[0][0]) if len(candidates)>1 else None
 if args.mode=='global':
  unique=gap is None or gap>=.035
 else:
  delta=candidates[0][1]-candidates[1][1]
  unique=np.linalg.norm(delta[:2])<=.05 and abs(wrap(delta[2]))<=.05
 support = [fixed_pose_support(tree, cloud[rr <= maxrange], median)
            for i, (cloud, rr) in enumerate(clouds) if i != len(clouds)//2]
 fixed_agreement = [row['agreement'] for row in support]
 inlier_angles=np.arctan2(p[d<=.1,1],p[d<=.1,0])
 sector_counts=np.histogram(inlier_angles,bins=np.linspace(-math.pi,math.pi,25))[0]
 passed=bool(agreement>=AGREEMENT_MIN and np.median(d)<=.04 and len(p)>=120 and pp[2]<=.05
     and unique and np.median(fixed_agreement)>=FIXED_AGREEMENT_MIN)
 results[str(maxrange)]=dict(passed=passed,pose=median.tolist(),rays=len(p),fraction_within10cm=agreement,
    agreement_threshold=AGREEMENT_MIN, fixed_agreement_threshold=FIXED_AGREEMENT_MIN,
    p50=float(np.median(d)),p95=float(np.percentile(d,95)),holdout_pose_pp=pp.tolist(),holdout=holdout,
    fixed_pose_holdout_fraction_median=float(np.median(fixed_agreement)),fixed_pose_support=support,
    separated_candidate_score_gap=gap,unique_hypothesis=bool(unique),
    optimizer_candidates=[dict(score=v,pose=x.tolist()) for v,x in candidates[:8]],
    inlier_sectors=sector_counts.tolist(),
    supported_sector_count=int(sum(sector_counts>=10)))
selected=next((key for key in ('8.0','4.0','3.0','2.5')
               if results.get(key,{}).get('passed')),'4.0')
if selected not in results:selected='8.0'
choice=results[selected]
if args.mode=='local' and not choice['passed']:
 # A bounded continuous-odometry prior distinguishes repetitive room corners;
 # require repeatable support in both independent range fits before re-anchoring.
 near,far=results['4.0'],results['8.0']
 def local_supported(fit):
  if ('pose' not in fit or not fit['unique_hypothesis'] or fit['p50']>.04
      or max(fit['holdout_pose_pp'])>.035):return False
  support=fit['fixed_pose_support']
  return bool(support and sum(s['inliers']>=170 and s['agreement']>=.65
      and s['supported_sectors']>=5 for s in support)>=.8*len(support))
 if (local_supported(near) and local_supported(far)
     and math.dist(near['pose'][:2],far['pose'][:2])<=.04
     and abs(wrap(near['pose'][2]-far['pose'][2]))<=.025
     and math.dist(far['pose'][:2],prior[:2])<=.20
     and abs(wrap(far['pose'][2]-prior[2]))<=.20):
  selected='8.0'
  choice=dict(far,passed=True,qualification='bounded_local_two_range_static_structure')
if not choice['passed'] and args.ignore_target_disk is not None:
 # A parked local fit near the P2 prop can see unmapped furniture off-axis.
 # Require two agreeing near-range fits with strong support and a long-range
 # fit consistent with both before using the localized pose.
 near=[results[str(radius)] for radius in (3.,4.)]
 far=results['8.0']
 def agrees(left,right,position,yaw):
  return (math.dist(left['pose'][:2],right['pose'][:2])<=position
          and abs(wrap(left['pose'][2]-right['pose'][2]))<=yaw)
 def supported(fit):
  return ('pose' in fit and fit['unique_hypothesis'] and fit['rays']>=180
          and fit['fraction_within10cm']>=.85 and fit['fixed_pose_holdout_fraction_median']>=.87
          and fit['p50']<=.028 and max(fit['holdout_pose_pp'])<=.03)
 if (all(map(supported,near)) and 'pose' in far and far['unique_hypothesis']
     and agrees(*near,.03,.035) and agrees(near[1],far,.07,.07)):
  choice=dict(near[1],passed=True,qualification='corroborated_local_near_ranges')
 else:
  close=[results[key] for key in ('2.5','3.0')]
  def close_supported(fit):
   return ('pose' in fit and fit['unique_hypothesis']
           and fit['fraction_within10cm']>=.85 and fit['fixed_pose_holdout_fraction_median']>=.87
           and sum(fit['inlier_sectors'])>=135 and fit['supported_sector_count']>=4
           and fit['p50']<=.026 and max(fit['holdout_pose_pp'])<=.035
           and agrees(fit,{'pose':prior},.07,.07))
  if all(map(close_supported,close)) and agrees(*close,.025,.025):
   selected='2.5'
   choice=dict(close[0],passed=True,qualification='parked_near_sectors_consistent_with_live_odometry')
if args.mode=='global' and all(d.get('passed') for d in results.values()):
 near_pose,far_pose=(np.asarray(results[k]['pose']) for k in ('4.0','8.0'))
 if np.linalg.norm(near_pose[:2]-far_pose[:2])>.08 or abs(wrap(near_pose[2]-far_pose[2]))>.08:
  choice=dict(choice,passed=False,reason='ranges_disagree')
elif args.mode == 'global' and not args.capture_odometry_seed and not choice['passed']:
 near, far = results['4.0'], results['8.0']
 if qualify_cluttered_global(near, far):
  selected = '4.0'
  choice = dict(near, passed=True, qualification='corroborated_global_static_structure')
 elif qualify_far_structure(near, far):
  selected = '8.0'
  choice = dict(far, passed=True, qualification='unique_far_structure_corroborated_by_near_scan')
require_parked()
seed_capture=None
if choice['passed'] and seed_scans:
 seed_capture=r/(args.output_prefix+'_odometry_scans.npz')
 np.savez_compressed(seed_capture,points=np.stack([s[0] for s in seed_scans]),valid=np.stack([s[1] for s in seed_scans]))
report=dict(at=time.time(),map_id=mm['map_id'],reference_manifest=str(reference),passed=choice['passed'],
    odometry_seed_scans=str(seed_capture) if seed_capture else None,
    pose=choice.get('pose') if choice['passed'] else None,diagnostic_best_pose=choice.get('pose'),range_m=float(selected),
    session_id=meta['session_id'],mode=args.mode,scan_stamp=max(stamps_all),prior=prior.tolist() if args.mode=='local' else None,
    qualification=choice.get('qualification','standard_scan_match'),
    search_bounds=bounds if args.mode=='local' else None,current_odom=odom,results=results,
    localization_only_target_disk_base=args.ignore_target_disk,target_points_excluded_per_scan=target_points_excluded,
    source='stationary live scans against saved occupancy map',rejection_reason=(choice.get('reason') or 'geometry_stability_or_hypothesis_gate_failed') if not choice['passed'] else None,
    independent_pose_truth=False,global_relocalization_validated=False,no_motion_commands=True)
if (r/(args.output_prefix+'.json')).exists():
 (r/(args.output_prefix+'_previous_'+str(time.time_ns())+'.json')).write_bytes((r/(args.output_prefix+'.json')).read_bytes())
b.save(r/(args.output_prefix+'.json'),report)
np.savez_compressed(r/(args.output_prefix+'_input.npz'),**{str(i):p for i,(p,rr) in enumerate(clouds)})
im=np.full((*a.shape,3),205,np.uint8);im[(a>=0)&(a<=25)]=250;im[a>=65]=20
im=cv2.resize(cv2.flip(im,0),None,fx=5,fy=5,interpolation=cv2.INTER_NEAREST)
def pixel(x,y):return round((x-g['origin'][0])/g['resolution']*5),round((g['height']-1-(y-g['origin'][1])/g['resolution'])*5)
if choice.get('pose'):
 pose=choice['pose'];p,rr=clouds[-1]
 for x,y in world(p[rr<=4.],pose):cv2.circle(im,pixel(x,y),1,(0,0,230),-1)
 cv2.circle(im,pixel(*pose[:2]),5,(230,70,0),-1)
 cv2.arrowedLine(im,pixel(*pose[:2]),pixel(pose[0]+.4*math.cos(pose[2]),pose[1]+.4*math.sin(pose[2])),(230,70,0),2)
cv2.imwrite(str(r/(args.output_prefix+'.png')),im)
print(json.dumps({k:v for k,v in report.items() if k!='results'}),flush=True)
print('RANGE_SUMMARY',json.dumps({k:{n:v for n,v in result.items() if n not in ('holdout','optimizer_candidates','fixed_pose_support')} for k,result in results.items()}),flush=True)
if not report['passed']:raise RuntimeError('current map pose not qualified; remain disarmed')
