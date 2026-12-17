"""Read-only compatibility check; never add another depth transform or restart nodes."""
import ast
import json


def validate_robot(source):
    tree = ast.parse(source)
    methods = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == 'send_ros']
    if len(methods) != 1:
        raise RuntimeError('expected one send_ros method')
    calls = [n for n in ast.walk(methods[0]) if isinstance(n, ast.Call)]
    stride = [n for n in calls if isinstance(n.func, ast.Name) and n.func.id == 'depth_stride2']
    if len(stride) != 1:
        raise RuntimeError('depth transport must contain exactly one depth_stride2 call')
    duplicate = [n for n in calls if isinstance(n.func, ast.Name) and n.func.id == 'deserialize_message'
                 and len(n.args) > 1 and isinstance(n.args[1], ast.Name) and n.args[1].id == 'Image']
    if duplicate:
        raise RuntimeError('duplicate Image transformation in depth transport')
    return {'stride_transforms': len(stride), 'duplicate_image_transform': False}


def validate_computer(source):
    compile(source, 'image_processing.py', 'exec')
    if 'stride=2 if m.width==self.info.width else 1' not in source:
        raise RuntimeError('computer must accept both full and half-resolution depth')
    if source.count('if depth.shape[:2]==(h,w) else depth') != 1:
        raise RuntimeError('repeated or missing RGB/depth resize conditional')
    return {'accepts_full_and_half_resolution': True}


def main():
    import baseline
    computer = (baseline.ROOT/'trace_autonomy/trace_autonomy/image_processing.py').read_text()
    code = "import pathlib,json; print(json.dumps(pathlib.Path('/home/ubuntu/ros2_ws/src/trace/trace_autonomy/trace_autonomy/offboard_bridge.py').read_text()))"
    robot = json.loads(baseline.remote_python(code))
    result = dict(robot=validate_robot(robot),computer=validate_computer(computer),
                  modified=False,restarted=False,motion_requested=False)
    print(json.dumps(result),flush=True)


if __name__ == '__main__':
    main()

