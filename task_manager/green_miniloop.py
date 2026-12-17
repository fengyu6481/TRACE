"""Two real patrols: discover -> persist -> query -> revisit -> fresh confirmation."""
import argparse,datetime,json,os,shlex,subprocess,sys,time
from pathlib import Path
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
from perception.green_block_demo import detect_green, match_single_green
from memory.green_demo_store import GreenMemory

def command(args,timeout=30):
    result=subprocess.run(args,capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=timeout)
    if result.stdout:print(result.stdout,flush=True)
    if result.returncode:raise RuntimeError(result.stderr or 'Command failed: '+str(args))
    return result

def run():
    parser=argparse.ArgumentParser();parser.add_argument('--onsite-confirmed',action='store_true');parser.add_argument('--resume-session');args=parser.parse_args()
    if not args.onsite_confirmed:raise SystemExit('Onsite forward/reverse supervision must be explicitly confirmed')
    config=json.loads((ROOT/'configs'/'green_miniloop.json').read_text(encoding='utf-8'))
    session=args.resume_session or ('green_miniloop_'+datetime.datetime.now().strftime('%Y%m%d_%H%M%S'))
    if Path(session).name!=session:raise ValueError('Invalid session name')
    folder=ROOT/'data'/'miniloop'/session
    if args.resume_session:
        if not (folder/'result.json').is_file():raise ValueError('Resume requires a recorded session')
    else:folder.mkdir(parents=True)
    database=GreenMemory(ROOT/config['event_database'])
    events=[];query=None;needs_operator=False
    if args.resume_session:
        previous=json.loads((folder/'result.json').read_text(encoding='utf-8'))
        if [event['event_id'].split(':')[-1] for event in previous['events']]!=['p1_observe','p1_return']:raise ValueError('Resume allowed only after exactly one completed patrol')
        if any(event['stop_reason']!='pulse_budget_complete' for event in previous['events']):raise ValueError('First patrol was interrupted; do not resume motion automatically')
        events.extend(previous['events'])
        archive=folder/'result_first_attempt.json'
        if not archive.exists():archive.write_text(json.dumps(previous,ensure_ascii=False,indent=2),encoding='utf-8')
    def pulse(event_id,patrol,direction,viewpoint):
        nonlocal needs_operator
        remote_dir=config['remote_data_root']+'/'+session+'/'+event_id
        invocation=' '.join(map(shlex.quote,['python','-u',config['remote_script'],'--output',remote_dir,'--direction',direction,'--seconds',str(config['pulse_seconds']),'--speed',str(config['speed_mps']),'--supervised-reverse-confirmed']))
        body='source /opt/ros/melodic/setup.bash && source /home/jetauto/jetauto_ws/devel/setup.bash && exec '+invocation
        remote='/bin/bash --noprofile --norc -c '+shlex.quote(body)
        needs_operator=True
        command(['ssh','-o','BatchMode=yes','-o','ConnectTimeout=8',config['ssh_alias'],remote],timeout=32)
        target=folder/event_id;target.mkdir()
        for filename in ['observation.jpg','observation.json','summary.json','samples.jsonl','watchdog.json']:
            command(['scp','-q','-o','BatchMode=yes',config['ssh_alias']+':'+remote_dir+'/'+filename,str(target/filename)],timeout=15)
        summary=json.loads((target/'summary.json').read_text())
        needs_operator=not summary['controller_zero_state_confirmed']
        metadata=json.loads((target/'observation.json').read_text())
        detection=detect_green(target/'observation.jpg',target/'annotated.jpg')
        (target/'detection.json').write_text(json.dumps(detection,ensure_ascii=False,indent=2),encoding='utf-8')
        unique=session+':'+event_id
        database.observe(unique,session,patrol,viewpoint,target/'observation.jpg',metadata,detection)
        entry={'event_id':unique,'patrol':patrol,'direction':direction,'viewpoint_id':viewpoint,'detection':detection['status'],'stop_reason':summary['stop_reason'],'nominal_command_distance_m':summary['nominal_command_distance_m'],'evidence_dir':str(target)}
        events.append(entry);print('EVENT',json.dumps(entry),flush=True)
        if summary['stop_reason']!='pulse_budget_complete' or not summary['controller_zero_state_confirmed']:
            raise RuntimeError('Motion did not meet segment conditions; stop chain: '+summary['stop_reason'])
        return {'event_id':unique,'metadata':metadata,'detection':detection,'viewpoint_id':viewpoint}
    result={'session_id':session,'status':'running','backend':config['backend'],'motion_control':'bounded timed straight pulses with laser guard and onsite supervision; not map navigation','target_identity_assumption':'one distinctive green block; color baseline only','events':events}
    try:
        if not args.resume_session:
            first=pulse('p1_observe',1,'forward','V_NEAR')
            if first['detection']['status']!='detected':raise RuntimeError('First patrol did not uniquely observe target; do not claim memory established')
            pulse('p1_return',1,'reverse','V_START_APPROX')
        history=database.last_confirmed(session,viewpoint_id='V_NEAR')
        if not history:raise RuntimeError('No valid persisted target memory')
        query_time=time.time()
        query={'query_id':session+':query','target':'green_block','state':'historical_candidate_pending_recheck','history_event_id':history['event_id'],'history_capture_unix':history['capture_unix'],'history_image':history['image_path'],'history_viewpoint_id':history['viewpoint_id'],'selected_recheck_viewpoint_id':history['viewpoint_id']}
        database.record_query(query['query_id'],session,query_time,history,query)
        (folder/'query_before_second_patrol.json').write_text(json.dumps(query,ensure_ascii=False,indent=2),encoding='utf-8')
        print('MEMORY_QUERY_BEFORE_SECOND_PATROL',json.dumps(query),flush=True)
        second=pulse('p2_recheck',2,'forward',query['selected_recheck_viewpoint_id'])
        if second['metadata']['image_capture_unix']<=history['capture_unix']:raise RuntimeError('Recheck image is not newer than history')
        primary_match=match_single_green(history['detection'],second['detection'])
        returned=pulse('p2_return',2,'reverse','V_START_APPROX')
        candidate=second
        selected_match=primary_match
        if not primary_match['matched']:
            if returned['metadata']['image_capture_unix']<=history['capture_unix']:raise RuntimeError('Return evidence not fresh')
            selected_match=match_single_green(history['detection'],returned['detection'])
            candidate=returned
        confirmed=selected_match['matched']
        result.update(status='confirmed' if confirmed else 'pending_recheck',query=query,fresh_evidence_event_id=candidate['event_id'],new_green_evidence_confirmed=confirmed,appearance_match=selected_match,near_view_status=second['detection']['status'],used_planned_return_for_confirmation=candidate is returned,physical_distance_measured=False,observation_events=database.count(session))
    except Exception as exc:
        result.update(status='failed_or_pending',error=repr(exc),query=query,operator_check_required=needs_operator,observation_events=database.count(session))
    (folder/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print('MINILOOP_RESULT',json.dumps(result,ensure_ascii=False),flush=True)
    if result['status']!='confirmed':raise SystemExit(2)

if __name__=='__main__':run()
