"""Back up and patch actual ROS sources, then qualify geometry on both hosts."""
import base64, hashlib, json, pathlib, py_compile, subprocess, sys
import baseline as b
module=(b.TOOLS/'region_geometry.py').read_bytes()
def patch(root,backup):
    folder=root/'trace_autonomy/trace_autonomy';gate=folder/'velocity_gate.py';text=gate.read_text()
    backup.mkdir(parents=True,exist_ok=True);(backup/'velocity_gate.py').write_text(text)
    (folder/'region_geometry.py').write_bytes(module)
    if 'from .region_geometry import polygon, motion_safe' not in text:
        text=text.replace('import pathlib','from .region_geometry import polygon, motion_safe\nimport pathlib',1)
        first=text.index('        if not b.get(\'confirmed\')',text.index('    def region('));last=text.index('        return b',first)
        text=text[:first]+'        polygon(b)\n'+text[last:]
        first=text.index('                for px,py in ');last=text.index('                st = ',first)
        text=text[:first]+"                if not motion_safe(b,x,y,yaw,v,w):\n                    raise ValueError('region_boundary')\n"+text[last:]
        old="                self.tf.lookup_transform('odom', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.05))"
        new="""                pose = self.tf.lookup_transform('odom', 'base_footprint', rclpy.time.Time(), timeout=Duration(seconds=0.05)).transform
                if not motion_safe(self.region(),pose.translation.x,pose.translation.y,0.,0.,0.):
                    raise ValueError('region_boundary')"""
        if old not in text:raise RuntimeError('arm patch mismatch')
        text=text.replace(old,new,1)
        gate.write_text(text)
    py_compile.compile(str(gate),doraise=True)
    return hashlib.sha256(gate.read_bytes()).hexdigest()

if __name__=='__main__':
    subprocess.run([sys.executable,str(b.TOOLS/'test_region_geometry.py')],check=True)
    out=b.session();local_hash=patch(b.ROOT,out/'boundary_source_before')
    remote_source=pathlib.Path(__file__).read_text().split("if __name__==")[0]
    remote_source=remote_source.replace('import baseline as b','')
    remote_source=remote_source.replace("module=(b.TOOLS/'region_geometry.py').read_bytes()",'module=base64.b64decode('+repr(base64.b64encode(module).decode())+')')
    code=remote_source+'\nprint(patch(pathlib.Path("/home/ubuntu/ros2_ws/src/trace"),pathlib.Path("/home/ubuntu/ros2_ws/src/trace/backups/classroom_mapping/'+json.loads((out/'manifest.json').read_text())['session_id']+'_boundary")))\n'
    robot_hash=b.remote_python(code,timeout=25).strip()
    test=base64.b64encode((b.TOOLS/'test_region_geometry.py').read_bytes()).decode()
    proof=b.remote_python('import sys,base64;sys.path.insert(0,"/home/ubuntu/ros2_ws/src/trace/trace_autonomy/trace_autonomy");exec(compile(base64.b64decode('+repr(test)+'),"geometry_tests","exec"))',timeout=25)
    b.save(out/'boundary_deployment.json',dict(local_gate_sha256=local_hash,robot_gate_sha256=robot_hash,geometry_sha256=hashlib.sha256(module).hexdigest(),tests=11,robot_test_output=proof))
    print('BOUNDARY_DEPLOYED_TESTED',local_hash,robot_hash,flush=True)
