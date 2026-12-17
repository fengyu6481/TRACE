#!/usr/bin/env python3
"""Restart the sensor/odometry link only. Never arms the chassis, never commands motion.

Purpose: verify that (a) commands can cross the bridge without being zeroed,
(b) the laser odometry guard reports ready, (c) clock offset is fresh.

Run inside WSL TRACE-Humble, after sourcing ROS:
  source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash
  cd "/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115" && python3 link_restart.py
"""
import argparse
import base64
import json
import pathlib
import subprocess
import sys
import time

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import baseline as b  # noqa: E402

ROOT = b.ROOT


def proc_args():
    return subprocess.check_output(['ps', '-eo', 'args'], text=True)


def read_json(path):
    try:
        return json.loads(pathlib.Path(path).read_text())
    except Exception:
        return None


def start_robot_side(rt):
    """[1/6] Robot launch + monitor. Skipped when the robot side never went down."""
    print('[1/6] 启动车端 hardware launch + robot_monitor ...', flush=True)
    payload = base64.b64encode((pathlib.Path(__file__).resolve().parent / 'robot_monitor.py').read_bytes()).decode()
    code = (
        'import pathlib,subprocess,os,json,base64\n'
        'root=pathlib.Path("/home/ubuntu/ros2_ws/src/trace")\n'
        'r=pathlib.Path(%r)\n'
        'if (root/"data/localization_fault.json").exists():raise RuntimeError("robot fault latched")\n'
        'ps=subprocess.check_output(["ps","-eo","args"],text=True)\n'
        'if any(k in ps for k in ["lib/trace_autonomy/velocity_gate","lib/ros_robot_controller/ros_robot_controller"]):'
        'raise RuntimeError("existing robot control instance")\n'
        'env=os.environ.copy();env["TRACE_RUNTIME_DIR"]=str(r)\n'
        'cmd=["ros2","launch","trace_autonomy","robot_offboard.launch.py"]\n'
        'p=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=open(r/"hardware.log","a"),'
        'stderr=subprocess.STDOUT,start_new_session=True,env=env)\n'
        '(r/"hardware.process.json").write_text(json.dumps(dict(pid=p.pid,cmd=cmd)))\n'
        '(r/"robot_monitor.py").write_bytes(base64.b64decode(%r))\n'
        'cmd2=["python3","-u",str(r/"robot_monitor.py"),str(r)]\n'
        'p2=subprocess.Popen(cmd2,stdin=subprocess.DEVNULL,stdout=open(r/"robot_monitor.log","a"),'
        'stderr=subprocess.STDOUT,start_new_session=True,env=env)\n'
        '(r/"robot_monitor.process.json").write_text(json.dumps(dict(pid=p2.pid,cmd=cmd2)))\n'
        'print(json.dumps(dict(runtime=str(r),pid=p.pid,monitor_pid=p2.pid)))\n'
    ) % (str(rt), payload)
    print(b.remote_python(code, timeout=40), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reuse-robot', action='store_true',
                        help='robot-side launch/monitor already running; rebuild only the computer side')
    args = parser.parse_args()
    out = b.session()
    print('SESSION:', out, flush=True)

    blockers = [k for k in ('trace_autonomy/offboard_bridge', '-m trace_autonomy.line_odometry')
                if k in proc_args()]
    if blockers:
        print('BLOCKED 电脑端仍有残留进程:', blockers)
        print('请先执行:  python3 baseline.py stop')
        return 2

    meta = json.loads((out / 'manifest.json').read_text())
    sid = meta['session_id']
    rt = ROOT / 'data' / 'nav_baseline_1115' / sid
    rt.mkdir(parents=True, exist_ok=True)

    if args.reuse_robot:
        print('[1/6] 车端 launch 与 monitor 已在运行，复用', flush=True)
    else:
        start_robot_side(rt)

    # ---------- 2. tunnels ----------
    print('[2/6] 启动 SSH 隧道 ...', flush=True)
    b.start_tunnels()

    # ---------- 3. computer bridge ----------
    print('[3/6] 启动 computer_bridge，等待时钟 ...', flush=True)
    b.spawn('computer_bridge', ['ros2', 'run', 'trace_autonomy', 'offboard_bridge',
                                '--role', 'computer', '--port', '28765'])
    end = time.monotonic() + 60
    while time.monotonic() < end:
        h = read_json(out / 'computer_bridge_health.json')
        if h and time.time() - h.get('stamp', 0) < 3 and h.get('connected') \
                and h.get('image_connected') and h.get('clock_offset') is not None \
                and (h.get('clock_rtt') or 1) < 0.1:
            print('  链路就绪 clock_offset=%.4f clock_rtt=%.4f'
                  % (h['clock_offset'], h['clock_rtt']), flush=True)
            break
        time.sleep(0.5)
    else:
        print('FAIL 链路/时钟 60s 内未就绪，查看 computer_bridge.log', flush=True)
        return 3

    # ---------- 4. robot sensor readiness ----------
    print('[4/6] 等待车端传感器就绪 ...', flush=True)
    end = time.monotonic() + 40
    ready = False
    while time.monotonic() < end:
        q = ('import json,pathlib,time\n'
             'r=pathlib.Path(%r)\n'
             'd={k:json.loads((r/k).read_text()) if (r/k).exists() else {} '
             'for k in ("robot_health.json","robot_bridge_health.json")}\n'
             'd["now"]=time.time()\n'
             'print(json.dumps(d))\n') % str(rt)
        try:
            st = json.loads(b.remote_python(q, timeout=12))
            if b.sensors_ready(st['robot_health.json'], st['robot_bridge_health.json'], st['now']):
                b.save(out / 'sensor_startup_acceptance.json', st)
                ready = True
                break
        except Exception:
            pass
        time.sleep(1.5)
    if not ready:
        print('FAIL 车端传感器未就绪，查看 hardware.log', flush=True)
        return 4

    # ---------- 5. computer processing nodes ----------
    print('[5/6] 启动 image_processing / line_odometry / odom_guard / scan_sync / depth_obstacles ...',
          flush=True)
    processing_started = time.time()
    b.spawn('image_processing', ['ros2', 'run', 'trace_autonomy', 'image_processing',
                                 '--ros-args', '-p', 'use_sim_time:=true'])
    b.spawn('line_odometry', ['python3', '-m', 'trace_autonomy.line_odometry',
                              '--ros-args', '-p', 'use_sim_time:=true',
                              '-p', 'max_range:=' + str(meta.get('odometry_max_range_m', b.ODOMETRY_RANGE))])
    b.spawn('odom_guard', ['ros2', 'run', 'trace_autonomy', 'laser_odom_guard',
                           '--ros-args', '-p', 'use_sim_time:=true',
                           '-p', 'input_topic:=/trace/line/odom'])
    b.spawn('scan_sync', ['ros2', 'run', 'trace_autonomy', 'scan_sync',
                          '--ros-args', '-p', 'use_sim_time:=true'])
    b.spawn('depth_obstacles', ['ros2', 'run', 'trace_autonomy', 'depth_obstacles',
                                '--ros-args', '-p', 'use_sim_time:=true'])

    # ---------- 6. self check ----------
    guard_file = ROOT / 'data' / 'odom_guard_state.json'
    print('[6/6] 等待链路出数（最多 90s，就绪即判定）...', flush=True)
    deadline = time.monotonic() + 90
    while time.monotonic() < deadline:
        g = read_json(guard_file) or {}
        s = read_json(out / 'scan_sync_health.json') or {}
        if (g.get('ready') and (s.get('accepted') or 0) > 0
                and (g.get('stamp') or 0) >= processing_started
                and (s.get('stamp') or 0) >= processing_started):
            break
        time.sleep(2)
    time.sleep(2)
    result = {'session': str(out), 'checked_at': time.time()}

    bridge = read_json(out / 'computer_bridge_health.json') or {}
    result['bridge'] = {k: bridge.get(k) for k in
                        ('connected', 'image_connected', 'clock_offset', 'clock_rtt',
                         'clock_sync_age', 'rx_bytes', 'topic_counts')}

    guard = read_json(ROOT / 'data' / 'odom_guard_state.json') or {}
    result['odom_guard'] = guard

    fault = (ROOT / 'data' / 'localization_fault.json')
    result['localization_fault'] = fault.exists()

    sync = read_json(out / 'scan_sync_health.json') or {}
    result['scan_sync'] = {k: sync.get(k) for k in ('accepted', 'missing', 'delay_p95')}

    lo_log = (out / 'line_odometry.log')
    if lo_log.exists():
        tail = lo_log.read_text(errors='replace').strip().splitlines()[-6:]
        result['line_odometry_tail'] = tail

    gw = read_json(out / 'gate_state.json') or {}
    result['gate'] = gw

    b.save(out / ('link_restart_' + str(int(time.time())) + '.json'), result)

    print('\n================ 自检结果 ================', flush=True)
    print(json.dumps(result, ensure_ascii=False, indent=2), flush=True)

    guard_age = time.time() - (guard.get('last_good') or 0)
    verdict = []
    verdict.append(('桥接连通', bool(result['bridge'].get('connected'))))
    verdict.append(('时钟新鲜(<60s)', (result['bridge'].get('clock_sync_age') or 9e9) < 60))
    verdict.append(('里程计 ready', bool(guard.get('ready'))))
    verdict.append(('里程计有跳动(<10s)', guard_age < 10))
    verdict.append(('无故障锁存', not result['localization_fault']))
    verdict.append(('scan 已配对', (result['scan_sync'].get('accepted') or 0) > 0))

    print('\n---------------- 判定 ----------------', flush=True)
    for name, ok in verdict:
        print(('  PASS  ' if ok else '  FAIL  ') + name, flush=True)
    print('\n全部通过即可进入下一步；任何 FAIL 请把上面整段输出发回。', flush=True)
    return 0 if all(ok for _, ok in verdict) else 5


if __name__ == '__main__':
    sys.exit(main())
