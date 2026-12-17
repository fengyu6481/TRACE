"""Print one-line health summary of the current session link."""
import json, pathlib, time

S = pathlib.Path('/mnt/e/robot engineer/TRACE/offboard/data/nav_baseline_1115/'
                 '20261125_103215_laboratory_observation')
for k in ('computer_bridge_health.json', 'scan_sync_health.json',
          'line_odometry_health.json', 'image_processing_health.json'):
    f = S / k
    if not f.exists():
        print(k, 'MISSING')
        continue
    d = json.loads(f.read_text())
    keep = {n: d.get(n) for n in ('connected', 'image_connected', 'topic_counts',
                                  'accepted', 'missing', 'count', 'error', 'pose')
            if n in d}
    print(k, 'age', round(time.time() - d.get('stamp', 0), 2), keep)
g = json.loads(pathlib.Path('/home/ubuntu/ros2_ws/src/trace/data/odom_guard_state.json').read_text())
print('odom_guard age', round(time.time() - g['last_good'], 2), 'ready', g['ready'])
print('localization_fault',
      pathlib.Path('/home/ubuntu/ros2_ws/src/trace/data/localization_fault.json').exists())
