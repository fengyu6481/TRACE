import json,subprocess,time,shlex,hashlib
import baseline
r=baseline.session();m=json.loads((r/'manifest.json').read_text());rr=m['robot_runtime'];archive=r/'robot_evidence_closed.tgz'
with archive.open('wb') as f:
 subprocess.run(baseline.SSH+['docker exec -u ubuntu jetauto tar -czf - -C '+shlex.quote(rr)+' .'],stdout=f,check=True,timeout=60)
m.update(closed_at=time.time(),status='closed_short_distance_verified_but_post_motion_map_match_failed',
         baseline_acceptance_complete=False,physical_origin_requires_reconfirmation_before_new_session=True,
         next_session_basis='pending separate onsite confirmation; closure itself does not confirm repositioning',
         robot_evidence_archive_sha256=hashlib.sha256(archive.read_bytes()).hexdigest())
baseline.save(r/'manifest.json',m);print('SESSION_CLOSED_WITH_ALL_ROBOT_EVIDENCE',r,flush=True)
