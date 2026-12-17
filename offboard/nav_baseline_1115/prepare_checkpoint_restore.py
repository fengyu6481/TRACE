import baseline
r=baseline.session();p=r/'line_odometry_keyframe_candidate.py';s=p.read_text()
needle="  self.pub=self.create_publisher(Odometry,'/trace/line/odom',qos_profile_sensor_data)"
insert='''  self.declare_parameter('reference_checkpoint','')
  checkpoint=self.get_parameter('reference_checkpoint').value
  if checkpoint:
   from scipy.spatial import cKDTree
   data=np.load(checkpoint,allow_pickle=False);pose=np.asarray(data['pose'],float)
   if pose.shape!=(3,) or not np.isfinite(pose).all():raise ValueError('invalid checkpoint pose')
   refs=[]
   for i in range(int(data['reference_count'][0])):
    points=np.asarray(data['points_'+str(i)],float);normals=np.asarray(data['normals_'+str(i)],float);key=np.asarray(data['key_pose_'+str(i)],float)
    if points.ndim!=2 or points.shape[1]!=2 or len(points)<120 or normals.shape!=points.shape or key.shape!=(3,) or not all(np.isfinite(x).all() for x in (points,normals,key)):raise ValueError('invalid checkpoint geometry')
    ref=LineReference.__new__(LineReference);ref.points=points;ref.normals=normals;ref.tree=cKDTree(points);refs.append((ref,key))
   if not 1<=len(refs)<=8:raise ValueError('invalid checkpoint count')
   self.references=refs;self.reference,self.key_pose=refs[-1];self.pose=pose
'''
if needle not in s:raise RuntimeError('candidate source mismatch')
s=s.replace(needle,insert+needle);compile(s,str(p),'exec');p.write_text(s);print('CANDIDATE_CHECKPOINT_LOAD_ADDED')
