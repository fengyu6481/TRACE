"""Restart the navigation stack so nav2.yaml edits actually load.

Everything nav2-owned dies first, so the fresh lifecycle manager configures and activates a
clean set instead of inheriting half-configured nodes from the previous attempt. The
localization stack (map_server, amcl, trace_localization_lifecycle) is left untouched.
"""
import os
import signal
import subprocess
import sys
import time

sys.path.insert(0, '/mnt/e/robot engineer/TRACE/offboard/nav_baseline_1115')
import baseline as b

KEEP = ('trace_localization_lifecycle',)


def nav2_pids():
    out = subprocess.run(['ps', '-eo', 'pid,args'], text=True, capture_output=True).stdout
    pids = []
    for line in out.splitlines():
        pid, _, args = line.strip().partition(' ')
        if not pid.isdigit():
            continue
        if 'nav2_' in args or 'navigation.launch.py' in args:
            if any(k in args for k in KEEP):
                continue
            pids.append(int(pid))
    return pids


for pid in nav2_pids():
    try:
        os.kill(pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
time.sleep(5)
print('left over:', subprocess.run(['ps', '-eo', 'args'], text=True, capture_output=True)
      .stdout.count('nav2_'), 'nav2 processes')
print('spawned', b.spawn('navigation', ['ros2', 'launch', 'trace_autonomy',
                                        'navigation.launch.py']).pid)
