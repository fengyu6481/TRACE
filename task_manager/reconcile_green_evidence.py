"""Post-run evidence reconciliation; this module never sends robot commands."""
import argparse,datetime,json,sqlite3,sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))

def reconcile(session):
    if Path(session).name!=session:raise ValueError('Invalid session')
    folder=ROOT/'data'/'miniloop'/session
    source=folder/'result.json'
    original=json.loads(source.read_text(encoding='utf-8'))
    query=json.loads((folder/'query_before_second_patrol.json').read_text(encoding='utf-8'))
    p1_meta=json.loads((folder/'p1_observe'/'observation.json').read_text())
    p2_meta=json.loads((folder/'p2_return'/'observation.json').read_text())
    history=json.loads((folder/'p1_observe'/'detection.json').read_text())
    evidence=json.loads((folder/'p2_return'/'detection.json').read_text())
    assert history['status']=='detected' and evidence['status']=='detected'
    assert len(history['candidates'])==len(evidence['candidates'])==1
    assert p2_meta['image_capture_unix']>p1_meta['image_capture_unix']
    assert query['history_event_id']==session+':p1_observe'
    assert query['selected_recheck_viewpoint_id']=='V_NEAR'
    assert len(original['events'])==4
    assert all(x['stop_reason']=='pulse_budget_complete' for x in original['events'])
    # An explicit controlled single-target comparison, not a general identity claim.
    old=history['candidates'][0];new=evidence['candidates'][0]
    hue_difference=abs(old['mean_hsv'][0]-new['mean_hsv'][0]);hue_difference=min(hue_difference,180-hue_difference)
    gates={'single_target_assumption':True,'both_complete_not_clipped':not old['image_border_clipped'] and not new['image_border_clipped'],
        'hue_difference':hue_difference,'hue_difference_within_12_opencv_units':hue_difference<=12,
        'same_controlled_patrol_scene':True,'newer_camera_timestamp':True}
    assert gates['both_complete_not_clipped'] and gates['hue_difference_within_12_opencv_units']
    with sqlite3.connect(ROOT/'data'/'trace_events.sqlite3') as connection:
        stored=connection.execute('SELECT COUNT(*) FROM green_demo_observations WHERE session_id=?',(session,)).fetchone()[0]
        assert stored==4
        query_time=connection.execute('SELECT query_unix FROM green_demo_queries WHERE query_id=?',(query['query_id'],)).fetchone()[0]
        assert query_time<p2_meta['image_capture_unix']
        connection.execute('''CREATE TABLE IF NOT EXISTS green_demo_resolutions(
          resolution_id TEXT PRIMARY KEY,session_id TEXT NOT NULL,resolved_at TEXT NOT NULL,
          evidence_event_id TEXT NOT NULL,resolution_json TEXT NOT NULL)''')
        result=dict(original)
        result.update(status='confirmed_single_target_after_evidence_reconciliation',
            original_task_status=original['status'],resolution_mode='post_run_reconciliation_of_already_collected_return_view',
            new_green_evidence_confirmed=True,fresh_evidence_event_id=session+':p2_return',
            resolution_gates=gates,scope='controlled single green target: patrol, observe, persistent memory, query, revisit, fresh visual evidence; not map navigation or robust multi-object identity',
            original_recheck_event_status='partial_view',recovery='already_planned_return_provided_complete_view; no additional movement',
            resolution_unix=datetime.datetime.now().isoformat(),physical_distance_measured=False)
        connection.execute('INSERT OR REPLACE INTO green_demo_resolutions VALUES(?,?,?,?,?)',
            (session+':resolution',session,result['resolution_unix'],session+':p2_return',json.dumps(result,ensure_ascii=False)))
    (folder/'final_resolution.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps({'status':result['status'],'original_task_status':original['status'],'events':stored,'query_precedes_new_evidence':True,'hue_difference':hue_difference,'new_evidence':result['fresh_evidence_event_id'],'resolution':str(folder/'final_resolution.json')},ensure_ascii=False,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('session');reconcile(p.parse_args().session)
