"""Qualify rolling keyframes using the same accepted geometric fits as odometry."""
import json,pathlib
import baseline as b
r=b.session();b.end_group('recorder')
source=b.ROOT/'trace_autonomy/trace_autonomy/line_odometry.py'
candidate=r/'line_odometry_rolling_reference.py'
text=source.read_text();old="info['rms']<.02 and info['fraction']>.6"
if old not in text:raise RuntimeError('unexpected reference update condition')
candidate.write_text(text.replace(old,"info['rms']<.035 and info['fraction']>.3"))
trial=sorted((r/'trials').iterdir())[-1]
previous=r/'replay_20261116_155818_candidate/reference_checkpoint.npz'
b.replay(trial,max_range=8.,candidate=candidate,checkpoint=previous)
print('ROLLING_REFERENCE_REPLAY_FINISHED',str(trial),flush=True)
