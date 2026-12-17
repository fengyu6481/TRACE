"""Replay the recorded mapping run with earlier geometric reference updates."""
import json,pathlib,shutil
import baseline as b
r=b.session();b.end_group('recorder')
source=b.ROOT/'trace_autonomy/trace_autonomy/line_odometry.py'
candidate=r/'line_odometry_early_keyframes.py'
text=source.read_text()
old="(np.linalg.norm(local[:2])>.15 or abs(local[2])>.12)"
new="(np.linalg.norm(local[:2])>.05 or abs(local[2])>.05)"
if old not in text:raise RuntimeError('unexpected owning source; refuse patch')
text=text.replace(old,new).replace("np.linalg.norm(relative(k,pose)[:2])>.12 or abs(relative(k,pose)[2])>.10", "np.linalg.norm(relative(k,pose)[:2])>.04 or abs(relative(k,pose)[2])>.04")
candidate.write_text(text)
trial=sorted((r/'trials').iterdir())[-1]
b.replay(trial,max_range=8.,candidate=candidate)
print('REPAIR_REPLAY_FINISHED',flush=True)
