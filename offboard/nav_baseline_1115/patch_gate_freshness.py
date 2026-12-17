"""Relax freshness windows and demote brief odometry loss from disarm to a hold."""
import pathlib

P = pathlib.Path('/home/ubuntu/ros2_ws/src/trace/trace_autonomy/trace_autonomy/velocity_gate.py')
src = P.read_text()

REPLACEMENTS = [
    (
        "        self.last_report = None\n        self.last_fault = None\n",
        "        self.last_report = None\n        self.last_fault = None\n"
        "        self.odom_hold_at = 0.0\n",
    ),
    (
        "        if abs(self.get_clock().now().nanoseconds * 1e-9 - stamp) < 0.5:\n"
        "            self.scan, self.scan_at = msg, time.monotonic()\n",
        "        if abs(self.get_clock().now().nanoseconds * 1e-9 - stamp) < 0.8:\n"
        "            self.scan, self.scan_at = msg, time.monotonic()\n",
    ),
    (
        "        if not state.get('ready') or abs(now-state.get('last_good',0))>.5:raise ValueError('odometry_not_ready')\n",
        "        if not state.get('ready') or abs(now-state.get('last_good',0))>1.:raise ValueError('odometry_not_ready')\n",
    ),
    (
        "                if now - self.scan_at > 0.5:\n                    raise ValueError('scan_stale')\n",
        "                if now - self.scan_at > 0.8:\n                    raise ValueError('scan_stale')\n",
    ),
    (
        "                if abs(age) > 0.5:\n                    raise ValueError('pose_stale')\n",
        "                if abs(age) > 0.8:\n                    raise ValueError('pose_stale')\n",
    ),
    (
        "                self.reason = 'armed'\n",
        "                self.reason = 'armed'\n                self.odom_hold_at = 0.0\n",
    ),
    (
        "                if self.reason in ('scan_stale','pose_stale','scan_invalid','localization_fault_latched','odometry_not_ready'):\n"
        "                    self.enabled = False\n",
        "                if self.reason == 'odometry_not_ready':\n"
        "                    # A short odometry dropout parks the chassis at zero velocity but keeps the\n"
        "                    # session armed, so a transport hiccup no longer ends the drive. Only a\n"
        "                    # sustained loss (3 s) disarms and needs an explicit human re-arm.\n"
        "                    if not self.odom_hold_at:\n"
        "                        self.odom_hold_at = time.monotonic()\n"
        "                    elif time.monotonic() - self.odom_hold_at > 3.0:\n"
        "                        self.enabled = False\n"
        "                elif self.reason in ('scan_stale','pose_stale','scan_invalid','localization_fault_latched'):\n"
        "                    self.enabled = False\n",
    ),
]

missing = [old for old, _ in REPLACEMENTS if old not in src]
if missing:
    raise SystemExit('PATTERN_MISSING: ' + repr(missing[0][:70]))

for old, new in REPLACEMENTS:
    src = src.replace(old, new, 1)

P.write_text(src)
compile(src, str(P), 'exec')
print('PATCH_OK lines=', len(src.splitlines()))
for token in ('odom_hold_at', '> 0.8', '> 1.', '>1.'):
    print(' contains', repr(token), src.count(token))
