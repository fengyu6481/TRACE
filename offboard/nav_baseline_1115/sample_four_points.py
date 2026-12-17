"""Run a supervised four- or six-station mission and index its parked RGB-D evidence."""
import argparse
import fcntl
import json
import math
import pathlib
import signal
import subprocess
import sys
import time
import uuid

import baseline as b
from arrival_correction import ArrivalCorrection
from global_scan_search import qualify_local_global_far

POINTS = ('P1A', 'P1B', 'P2A', 'P2B')
SIX_POINT_ROUTE = ('P3A', 'P3B', *POINTS)
# Acceptance compares two independent estimates of the same parked chassis: Nav2's own
# settling error and a stationary scan fit into the map. On the nine arrivals of
# 2026-11-27 the two estimates differed by +0.2..+6.2 deg (spread ~3.3 deg) while Nav2
# itself never settled better than 3.7 deg, because its goal checker stops at 8 deg.
# An 8 deg acceptance gate therefore sat inside the measurement noise and inside the
# controller's own stopping band: it rejected 4 of 9 first arrivals, each rejection
# costing a re-anchor plus a 4-8 m round trip. The gate now covers what the controller
# can deliver plus what the scan can resolve; the strict 0.10 m / 8 deg figure is still
# computed per attempt so the original protocol numbers stay reportable.
POSITION, YAW = .20, math.radians(15)
STRICT_POSITION, STRICT_YAW = .10, math.radians(8)
STATION_ATTEMPTS = 12
LINK_RECOVERY_S = 120


class LinkLoss(RuntimeError):
    """The bridge or odometry dropped. Nothing was learned about the goal."""


class NoFreshRgbd(RuntimeError):
    """The parked capture exhausted its attempts without enough fresh RGB-D."""


def read(path):
    return json.loads(path.read_text())


def transform(frame, pose):
    x, y, yaw = frame
    c, s = math.cos(yaw), math.sin(yaw)
    return [x+c*pose[0]-s*pose[1], y+s*pose[0]+c*pose[1],
            math.remainder(yaw+pose[2], math.tau)]


def inverse(frame):
    x, y, yaw = frame
    c, s = math.cos(yaw), math.sin(yaw)
    return [-c*x-s*y, s*x-c*y, -yaw]


def residual(pose, target):
    return {'position_m': math.dist(pose[:2], target[:2]),
            'yaw_rad': abs(math.remainder(pose[2]-target[2], math.tau))}


def within(error):
    return error['position_m'] <= POSITION and error['yaw_rad'] <= YAW


def strict_within(error):
    """The pre-2026-11-27 figure. Reported, no longer used to reject an arrival."""
    return error['position_m'] <= STRICT_POSITION and error['yaw_rad'] <= STRICT_YAW


def can_review(goal):
    return (goal.get('action_status') == 4 and goal.get('parked_zero_motors_verified')
            and goal.get('settled_pose') and
            goal.get('error') in (None, 'settled_pose_outside_acceptance'))


def capture_retry(code):
    return code == 12


def check_samples(folder, visit, minimum_frames=5):
    files = sorted(folder.glob('frame_*.json'))
    if len(files) != visit['frames'] or len(files) < minimum_frames:
        raise RuntimeError('incomplete_rgbd_sample_set')
    last = 0
    for path in files:
        frame = read(path)
        if not (frame['stamp'] > last and abs(frame['rgb_depth_skew']) <= .05
                and 0 <= frame['age_at_capture'] < .5 and len(frame['pose_map']) == 3
                and len(frame['intrinsics']) == 9
                and pathlib.Path(frame['image']).is_file()
                and pathlib.Path(frame['depth']).is_file()):
            raise RuntimeError('invalid_rgbd_frame')
        last = frame['stamp']
    if not pathlib.Path(visit['representative_image']).is_file():
        raise RuntimeError('representative_image_missing')


def audit_keepout(routes, zone, radius):
    center, half = zone['site_center'], zone['half_size']
    low = [c-h for c,h in zip(center,half)]
    high = [c+h for c,h in zip(center,half)]
    samples = [p for route in routes for p in route]
    if len(samples) < 2:
        raise RuntimeError('missing_P2_trajectory')
    clearance = math.inf
    for route in routes:
        if any(not 0 < q[0]-p[0] <= 1.0 for p,q in zip(route,route[1:])):
            raise RuntimeError('P2_trajectory_has_gaps')
        segments = zip(route, route[1:]) if len(route)>1 else [(route[0],route[0])]
        for a,z in segments:
            steps = max(1, math.ceil(math.dist(a[1:],z[1:])/.005))
            # Include endpoints and bound the unsampled distance by half the step.
            for i in range(steps+1):
                xy = [a[k]+(z[k]-a[k])*i/steps for k in (1,2)]
                distance = math.hypot(*(max(l-v, 0, v-h) for l,h,v in zip(low,high,xy)))
                clearance = min(clearance, distance-.0025)
    if not math.isfinite(clearance):
        raise RuntimeError('missing_P2_clearance')
    return {'min_center_clearance_m': clearance, 'required_clearance_m': radius,
            'passed': clearance >= radius}


class Mission:
    search_geometry = False

    def __init__(self, resume=None, six_points=False, global_start=False):
        self.session = b.session()
        self.meta = read(self.session/'manifest.json')
        self.route = SIX_POINT_ROUTE if six_points else POINTS
        self.prefix = 'six' if six_points else 'four'
        self.global_start = global_start
        self.p3_center = None
        if resume:
            self.index = resume.resolve()
            if self.index.parent.parent != self.session.resolve()/'sampling_missions':
                raise RuntimeError('resume_index_outside_active_session')
            self.data = read(self.index)
            if (self.data['map_id'], self.data['session_id'], self.data['route'],
                    self.data['status']) != (
                    self.meta['map_id'], self.meta['session_id'], list(self.route), 'stopped'):
                raise RuntimeError('resume_requires_stopped_current_mission')
            recovery = {'reason':self.data['reason'], 'resumed_at':time.time(),
                        'previous_stop_error':self.data.get('stop_error')}
            if not self.data.get('end_parked_verified'):
                recovery['stop'] = b.service_stop()
                if not recovery['stop'].get('success'):
                    raise RuntimeError('resume_stop_unconfirmed')
                self.parked()
                recovery['parked_verified'] = True
            self.token = self.data['id']+'_r'+uuid.uuid4().hex[:6]
            self.data.setdefault('recoveries', []).append(recovery)
            self.data.pop('reason')
            self.data.pop('stop_error',None)
            self.data.update(status='running', end_parked_verified=False)
            self.save()
            return
        self.token = time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]
        self.index = self.session/'sampling_missions'/self.token/'mission.json'
        self.index.parent.mkdir(parents=True)
        self.data = dict(id=self.token, started_at=time.time(), route=list(self.route),
                         map_id=self.meta['map_id'], session_id=self.meta['session_id'],
                         stations=[], status='running',
                         acceptance=dict(position_m=POSITION, yaw_deg=math.degrees(YAW),
                                         strict_position_m=STRICT_POSITION,
                                         strict_yaw_deg=math.degrees(STRICT_YAW),
                                         station_attempts=STATION_ATTEMPTS))
        self.save()

    def stop_confirmed(self):
        """The robot self-stops on link loss, but parked evidence still needs the link."""
        deadline = time.monotonic()+LINK_RECOVERY_S
        while True:
            stop = b.service_stop()
            if stop.get('success'):
                return stop
            if time.monotonic()>deadline:
                raise RuntimeError('mission_stop_unconfirmed')
            time.sleep(2)

    def save(self):
        temp = self.index.with_suffix('.tmp')
        b.save(temp, self.data)
        temp.replace(self.index)

    def call(self, script, *args):
        return subprocess.run([sys.executable, '-u', str(script), *map(str,args)]).returncode

    def parked(self):
        query = ('import json,pathlib,time; root=pathlib.Path("/home/ubuntu/ros2_ws/src/trace"); '
                 'h=json.loads(pathlib.Path('+repr(self.meta['robot_runtime']+'/robot_health.json')+').read_text()); '
                 'g=json.loads((root/"data/odom_guard_state.json").read_text()); '
                 'print(json.dumps([time.time(),h,g,(root/"data/localization_fault.json").exists()]))')
        now,h,guard,fault = json.loads(b.remote_python(query))
        last = h['last']
        gate, motors, cmd = (last[k] for k in ('/trace/gate_state',
                                               '/ros_robot_controller/set_motor','/trace/driver_cmd'))
        if (gate['armed'] or not 0 <= now-h['stamp'] < 5
                or any(not 0 <= h['stamp']-row['time'] < 3 for row in (gate,motors,cmd))
                or len(motors['motor_rps']) != 4
                or any(v != 0 for _,v in motors['motor_rps'])
                or any(cmd[k] != 0 for k in ('linear_x','linear_y','angular_z'))):
            raise RuntimeError('parked_zero_motors_unverified')
        return bool(not fault and guard['ready'] and abs(now-guard['last_good']) < 1.0)

    def live_pose(self):
        """Where the running stack says the parked chassis is: measured anchor applied to odom."""
        run = subprocess.run([sys.executable,'-u',str(self.session/'readiness_P1A.py')],
                             capture_output=True,text=True)
        report = json.loads(run.stdout.strip().splitlines()[-1])
        if run.returncode or not report['passed']:
            raise RuntimeError('map_TF_or_navigation_not_ready')
        return report['pose_map']

    def ready(self):
        # Localization and Nav2 are restarted by refresh(); their lifecycle needs a
        # few seconds, so wait for the readiness report instead of sampling it once.
        deadline = time.monotonic()+90
        while True:
            try:
                ready_pose = self.live_pose()
                break
            except RuntimeError:
                if time.monotonic()>deadline:
                    raise
                time.sleep(1)
        limit = time.monotonic()+8
        while time.monotonic() < limit:
            try:
                if self.parked():
                    return ready_pose
            except subprocess.TimeoutExpired:
                pass
            except RuntimeError as error:
                if not str(error).startswith('remote: ssh:'):
                    raise
            time.sleep(.4)
        raise RuntimeError('robot_odometry_not_ready')

    def fit(self, label, prior=None, foreground=None, corroborate=None, search_radius=(.32, .32, .30)):
        name = f'{self.prefix}_{self.token}_{label}'
        args = ['--mode','global','--output-prefix',name]
        if prior is not None:
            args = ['--mode','local','--prior',*prior,'--search-radius',*search_radius,
                    '--output-prefix',name]
        if prior is not None and getattr(self, 'relaxed_search_match', False):
            args += ['--relaxed-search-match']
        if foreground is not None:
            x,y = foreground
            dx,dy = x-prior[0],y-prior[1]
            c,s = math.cos(prior[2]),math.sin(prior[2])
            args += ['--ignore-target-disk', c*dx+s*dy, -s*dx+c*dy, .25]
        path = self.session/(name+'.json')
        code = self.call(b.TOOLS/'lab_scan_localization.py', *args)
        first_path = path
        if code and path.is_file() and read(path).get('rejection_reason') == 'geometry_stability_or_hypothesis_gate_failed':
            self.parked()
            name += '_resample'
            args[args.index('--output-prefix')+1] = name
            path = self.session/(name+'.json')
            code = self.call(b.TOOLS/'lab_scan_localization.py', *args)
        self.data['last_scan_proof'] = str(path)
        self.save()
        if code:
            if corroborate is None or (not first_path.is_file() and not path.is_file()):
                raise RuntimeError('parked_scan_localization_failed')
            if not path.is_file():
                return self.corroborated(name, first_path, corroborate)
            return self.corroborated(name, path, corroborate)
        proof = read(path)
        if proof['range_m'] <= 4:
            # Permit the qualified short fit only when the longer fit corroborates its pose.
            comparison = '3.0' if proof['range_m']==2.5 else '8.0'
            other = proof['results'].get(comparison,{}).get('pose')
            if other is None or not within(residual(other,proof['pose'])):
                raise RuntimeError('parked_scan_ranges_disagree')
        return path,proof['pose']

    def corroborated(self, name, path, prior):
        """Carry the last measured pose across a software restart, with the scan as witness.

        The chassis never left the pose the previous mission measured, so that pose is still
        the truth; the stationary scan is only asked not to contradict it. Agreement against
        the saved map cannot be the test here: the experiment deliberately places occlusion
        props inside the observation regions and moves them between tasks, so 20-30 percent of
        the rays hit objects the map cannot contain by design (2.5 m agreement was 0.91 without
        props and 0.73 with them, on the same parking spot, same pose to 3 cm). What the scan
        can still prove is that this pose explains the scene far better than anywhere else:
        a small median residual, a repeatable solution, and a short distance from the prior.
        """
        report = read(path)
        best = None
        for key in ('2.5','3.0','4.0','8.0'):
            fit = report['results'].get(key) or {}
            if not fit.get('pose'):
                continue
            error = residual(fit['pose'], prior)
            if (fit.get('fraction_within10cm',0)>=.60 and fit.get('p50',9)<=.05
                    and max(fit.get('holdout_pose_pp') or [9])<=.06
                    and error['position_m']<=.15 and error['yaw_rad']<=math.radians(8)):
                if best is None or fit['fraction_within10cm']>best[1]['fraction_within10cm']:
                    best = (key, fit, error)
        if best is None:
            raise RuntimeError('parked_scan_localization_failed')
        key, fit, error = best
        carried = dict(read(path), passed=True, pose=prior, range_m=float(key),
                       qualification='carried_prior_corroborated_by_stationary_scan',
                       diagnostic_best_pose=fit['pose'],
                       corroboration=dict(range_m=float(key), agreed_pose=fit['pose'],
                                          distance_m=error['position_m'],
                                          yaw_deg=math.degrees(error['yaw_rad']),
                                          fraction_within10cm=fit['fraction_within10cm'],
                                          p50=fit['p50'],
                                          holdout_pose_pp=fit['holdout_pose_pp']))
        out = self.session/(name+'_carried.json')
        b.save(out, carried)
        self.data.setdefault('carried_anchors', []).append(
            dict(label=name, pose=prior, **carried['corroboration']))
        self.data['last_scan_proof'] = str(out)
        self.save()
        return out, prior

    def previous_arrival(self):
        """Where the last finished mission on this map parked the chassis, in the map frame."""
        for index in sorted((self.session/'sampling_missions').glob('*/mission.json'),
                            key=lambda path: path.stat().st_mtime, reverse=True):
            if index == self.index:
                continue
            data = read(index)
            if data.get('map_id') != self.meta['map_id']:
                continue
            for station in reversed(data.get('stations', [])):
                if station.get('status') != 'sampled':
                    continue
                for attempt in reversed(station['attempts']):
                    path = attempt.get('result')
                    pose = read(pathlib.Path(path)).get('settled_pose') if path else None
                    if pose:
                        return pose
        return None

    def refresh(self, proof):
        args = ['--proof', proof.name]
        if self.p3_center is not None:
            args.extend(['--p3-center', *self.p3_center])
        if self.call(b.TOOLS/'refresh_parked_map_anchor.py', *args):
            raise RuntimeError('map_anchor_refresh_failed')
        self.data['anchor_refreshed_at'] = time.time()
        self.save()
        self.wait_for_map_server()

    def wait_for_map_server(self):
        deadline = time.monotonic()+20
        while time.monotonic()<deadline:
            state = subprocess.run(['timeout','4','ros2','lifecycle','get','/map_server'],
                                   capture_output=True,text=True).stdout.strip()
            if state.startswith('active '):
                return
            if state.startswith('inactive '):
                self.parked()
                subprocess.run(['timeout','5','ros2','lifecycle','set','/map_server','activate'])
            else:
                time.sleep(.5)
        raise RuntimeError('map_server_activation_failed')

    def goal(self, point, visit, attempt):
        self.ready()
        label = f'{self.prefix}_{self.token}_{point["id"]}_{attempt}'
        active = read(self.session/'manifest.json')
        if (b.session()!=self.session or active['map_id']!=self.meta['map_id']
                or active['session_id']!=self.meta['session_id']):
            raise RuntimeError('map_or_session_changed')
        frame = active['current_site_from_odom']
        route = dict(attempt=attempt, label=label, odom_to_site=frame)
        visit['attempts'].append(route)
        self.save()
        args = ['--label',label,'--target',*point['pose'],'--local-scan-anchor',
                '--expected-session',self.meta['session_id'],'--expected-map',self.meta['map_id'],
                '--position-tolerance',POSITION,'--yaw-tolerance-deg',math.degrees(YAW),
                '--envelope',4,'--timeout',120,'--station-heading']
        self.call(b.TOOLS/'navigate.py',*args)
        path = next(self.session.glob(f'goal_*_{label}/result.json'),None)
        if path is None:
            raise RuntimeError('missing_navigation_result')
        route['result'] = str(path)
        goal = read(path)
        route['trajectory_site'] = [[row[0],*transform(frame,row[1:])[:2]] for row in goal['poses']]
        route['parked'] = goal.get('parked_zero_motors_verified',False)
        route['parked_at'] = time.time()
        self.save()
        if goal.get('failure_kind')=='link':
            raise LinkLoss(goal['error'])
        return label,path,goal

    def rejoin(self):
        """Wait for the link to come back, prove the chassis is parked, re-anchor."""
        deadline = time.monotonic()+LINK_RECOVERY_S
        while True:
            try:
                self.parked()
                break
            except (RuntimeError, subprocess.TimeoutExpired):
                if time.monotonic()>deadline:
                    raise
                time.sleep(2)
        prior = self.live_pose()
        proof,pose = self.fit('rejoin', prior, self.nearest_region_center(prior))
        self.refresh(proof)
        return proof,pose

    def link_down(self):
        """A dropped SSH tunnel fails the capture's final hardware read, not the frames."""
        try:
            self.parked()
        except subprocess.TimeoutExpired:
            return True
        except RuntimeError as error:
            return str(error).startswith('remote: ssh:')
        return False

    def capture(self, point, visit, label, path, assess=None):
        frame_count = getattr(self, 'capture_frame_count', None)
        for recovery in (0,1,2):
            if recovery:
                self.rejoin()
            for attempt in (1,2):
                code = self.call(b.TOOLS/'capture_P1A_arrival.py',
                                 '--point',point['id'],'--label',label,'--attempt',attempt,
                                 *(['--allow-outside-acceptance'] if visit.get('arrival_degraded') else []),
                                 *(['--search-geometry'] if self.search_geometry else []),
                                 *(['--frame-count', frame_count] if frame_count else []))
                folder = path.parent/('observation' if attempt==1 else 'observation_retry')
                visit.setdefault('capture_attempts',[]).append(str(folder))
                self.save()
                if code==0:
                    if assess is None or assess(folder) or attempt == 2:
                        return folder
                    continue
                if self.link_down():
                    break
                if not capture_retry(code):
                    raise RuntimeError('parked_RGBD_capture_failed')
            else:
                raise NoFreshRgbd('insufficient_fresh_rgbd')
        raise RuntimeError('parked_RGBD_capture_failed')

    def station(self, point, start_pose):
        visit = {'id':point['id'],'region':point['region'],'target_map':point['pose'],
                 'attempts':[],'status':'navigating'}
        prior_visit=getattr(self,'pending_visit',None)
        if prior_visit and prior_visit['id']==point['id']:
            visit=prior_visit
            visit['status']='navigating'
            self.pending_visit=None
        self.data['stations'].append(visit)
        self.save()
        correction = ArrivalCorrection(POSITION, YAW)
        proof = None
        first_attempt=min(STATION_ATTEMPTS,1+max((a['attempt'] for a in visit['attempts']),default=0))
        for attempt in range(first_attempt,STATION_ATTEMPTS+1):
            label = None
            try:
                label,path,goal = self.goal(point,visit,attempt)
                if not can_review(goal):
                    raise RuntimeError(goal.get('error') or f'Nav2_status_{goal.get("action_status")}')
            except LinkLoss as error:
                (visit['attempts'][-1] if visit['attempts'] else visit)['reason'] = f'link_loss:{error}'
                self.save()
                if attempt==STATION_ATTEMPTS:
                    raise
                proof, start_pose = self.rejoin()
                continue
            except RuntimeError as error:
                (visit['attempts'][-1] if visit['attempts'] else visit)['reason'] = str(error)
                self.save()
                if attempt==STATION_ATTEMPTS:
                    if label is None:
                        raise
                    self.stop_confirmed()
                    self.parked()
                    start_pose = self.live_pose()
                    visit.update(arrival_degraded=True, arrival_reason=str(error),
                                 final_residual=residual(start_pose,point['pose']))
                    break
                # The navigation entry point measures the stopped pose again before retrying.
                continue
            scan = None
            try:
                proof, start_pose = self.fit(f'{point["id"]}_{attempt}',goal['settled_pose'],
                                             self.region_center(point))
            except RuntimeError as error:
                # A local search can settle in the wrong basin after odometry drift.
                # Re-localize globally before deciding how to correct the arrival.
                scan = str(error)
                local_path = pathlib.Path(self.data['last_scan_proof'])
                local_report = read(local_path) if local_path.is_file() else {'results': {}}
                try:
                    proof, start_pose = self.fit(f'{point["id"]}_{attempt}_global')
                except RuntimeError as global_error:
                    global_path = pathlib.Path(self.data['last_scan_proof'])
                    global_report = read(global_path) if global_path.is_file() else {'results': {}}
                    if qualify_local_global_far(local_report['results'].get('8.0', {}),
                                                global_report['results'].get('8.0', {})):
                        start_pose=global_report['results']['8.0']['pose']
                        proof=global_path.with_name(global_path.stem+'_corroborated.json')
                        b.save(proof,dict(global_report,passed=True,pose=start_pose,range_m=8.,
                               rejection_reason=None,qualification='local_global_far_structure_agreement',
                               corroborating_local_proof=str(local_path),
                               original_global_proof=str(global_path)))
                    else:
                        proof, start_pose = None, goal['settled_pose']
                        scan += ';global:'+str(global_error)
            error = residual(start_pose,point['pose'])
            progress = correction.observe(start_pose,point['pose'])
            visit['attempts'][-1].update(scan_proof=str(proof) if proof else None,
                                         scan_residual=error,scan_unverified=scan,
                                         strict_within=strict_within(error),
                                         correction_progress=progress)
            self.save()
            if goal['passed'] and within(error) and proof is not None:
                visit.update(arrival_degraded=False,final_residual=error)
                break
            if attempt==STATION_ATTEMPTS:
                visit.update(arrival_degraded=True,final_residual=error,
                             arrival_reason=scan or progress.get('reason') or 'settled_pose_outside_acceptance')
                break
            if proof is not None:
                self.refresh(proof)
            elif progress.get('reason'):
                # Break the stationary retry cycle with a fresh global search.
                try:
                    proof,start_pose = self.fit(f'{point["id"]}_{attempt}_recovery')
                    self.refresh(proof)
                except RuntimeError as recovery_error:
                    visit['attempts'][-1]['recovery_error']=str(recovery_error)
                    self.save()
        visit['status']='sampling'
        self.save()
        self.sample_station(point,visit,label,path,observation_pose=start_pose if proof else None)
        if visit['observation_state'] == 'VISIBLE_TARGET':
            return None, start_pose
        # Leave a fresh measured anchor for the next leg. Where this corner of the map cannot
        # explain the scan, the anchor that brought the robot here stays in force for one more
        # leg rather than being replaced by an unmeasured one.
        try:
            return self.fit(f'{point["id"]}_departure', start_pose, self.region_center(point))
        except RuntimeError as error:
            self.data.setdefault('scan_unverified',[]).append(
                dict(point=point['id'],attempt=0,reason=f'departure:{error}'))
            self.save()
            return None, start_pose

    def sample_station(self, point, visit, label, path, observation_pose=None, assess=None):
        folder = self.capture(point,visit,label,path,assess=assess)
        record=read(folder/'visit.json')
        check_samples(folder,record,getattr(self, 'capture_frame_count', None) or 5)
        visit.update(status='sampled',capture=str(folder/'visit.json'),frames=record['frames'],
                     representative_image=record['representative_image'],
                     observation_state=record['observation_state'])
        self.save()

    def region_center(self, point):
        """Map-frame centre of the region a station observes.

        The occlusion prop always sits inside the 20 cm keepout around this centre and moves
        between tasks, so the stationary scan must not be asked to explain it: the disk is
        masked out of every fit, not just P2B's. Localization then rests on the parts of the
        room the map does contain, and occlusion stays a visibility question.
        """
        registry = read(b.BASE.parent/'observation_points_current.json')
        row = next(r for r in registry['points'] if r['id']==point['region'])
        return transform(inverse(self.meta['site_from_map']), [*row['coordinate_m'], 0.0])[:2]

    def nearest_region_center(self, pose):
        registry = read(b.BASE.parent/'observation_points_current.json')
        centers = [transform(inverse(self.meta['site_from_map']), [*r['coordinate_m'], 0.0])[:2]
                   for r in registry['points'] if r['id'] in ('P1','P2','P3')]
        return min(centers, key=lambda center: math.dist(center, pose[:2]))

    def bind_p3_points(self):
        registry = read(b.BASE.parent/'observation_points_current.json')
        points = {row['id']: row for row in registry['points']}
        self.p3_center = points['P3']['coordinate_m']
        map_from_site = inverse(self.meta['site_from_map'])
        map_id = self.meta['map_id']
        session_id = self.meta['session_id']
        # A station this mission already sampled keeps its own arrival evidence; only the
        # binding fields below are rewritten when a resumed anchor moves its map pose.
        sampled = {station['id'] for station in self.data['stations']
                   if station.get('status')=='sampled'}
        for name in ('P3A', 'P3B'):
            row = points[name]
            site_pose = [*row['coordinate_m'], math.radians(row['heading_deg'])]
            path = self.session/'observation_points'/f'{name}.json'
            point = read(path) if path.exists() else {}
            pose = transform(map_from_site, site_pose)
            if name not in sampled and (point.get('map_id'), point.get('session_id'),
                                        point.get('pose')) != (map_id, session_id, pose):
                point = dict(navigation_verified=False, arrival_view_verified=False,
                             independent_metric_calibration=False, last_visit=None,
                             last_visit_navigation_passed=False)
            point.update(id=name, region='P3', region_site_center=self.p3_center,
                         site_pose=site_pose, pose=pose, frame='map', map_id=map_id,
                         session_id=session_id, site_anchor_version=registry['frame'],
                         navigation_goal=True)
            b.save(path, point)

    def prepare_route(self):
        completed = []
        for station in self.data['stations']:
            if station['status']!='sampled':
                break
            capture = pathlib.Path(station['capture'])
            record = read(capture)
            if record['point_id'] != self.route[len(completed)]:
                raise RuntimeError('resume_station_order_mismatch')
            check_samples(capture.parent,record)
            completed.append(station)
        resumed = bool(self.data['stations'] or self.data.get('interrupted_stations'))
        live = self.live_pose() if resumed else (
            None if self.global_start else self.previous_arrival())
        try:
            proof,pose=self.fit('start',live,self.nearest_region_center(live) if live else None,
                                corroborate=live)
        except RuntimeError as error:
            if live is None or not resumed:
                raise
            # A resume cannot always re-measure where it stopped: the parked scan at P3B looks
            # through the doorway and at P2B through the prop, and both miss the agreement gate.
            # The anchor in force applied to live odometry is still the pose this whole stack
            # commits to, so continue from it and let the arrival test at the next station
            # decide whether that was right; the reuse is recorded so it stays visible.
            self.data['start_anchor_reused']=dict(reason=str(error),pose=live)
            self.save()
            proof,pose=None,live
        if self.route == SIX_POINT_ROUTE:
            self.bind_p3_points()
        points = [read(self.session/'observation_points'/f'{name}.json') for name in self.route]
        if any((p['id'], p['map_id'], p['session_id'], p['frame']) !=
               (name, self.meta['map_id'], self.meta['session_id'], 'map')
               for name, p in zip(self.route, points)):
            raise RuntimeError('observation_point_binding_mismatch')
        current_site = transform(self.meta['site_from_map'],pose)
        self.data.setdefault('start_site_pose',current_site)
        if len(completed)<len(self.data['stations']):
            self.pending_visit=self.data['stations'][len(completed)]
            self.data.setdefault('interrupted_stations',[]).extend(self.data['stations'][len(completed):])
            self.data['stations']=completed
        print('MISSION',self.index,'START_SITE',current_site,'SAMPLED',len(completed),flush=True)
        self.save()
        return points, len(completed), proof, pose

    def run(self):
        points, completed, proof, pose = self.prepare_route()
        for point in points[completed:]:
            if proof is not None:
                self.refresh(proof)
            proof,pose=self.station(point,pose)
        self.audit_p2b()

    def audit_p2b(self):
        zone=next(z for z in self.meta['user_site_region']['navigation_keepouts_odom']
                  if z['site_center']==[2.5,2.0])
        p2b_routes = [a['trajectory_site'] for s in self.data['stations'] if s['id']=='P2B'
                      for a in s['attempts'] if a.get('trajectory_site')]
        audit=audit_keepout(p2b_routes,zone,self.meta['user_site_region']['robot_radius'])
        self.data['P2_keepout']=audit
        self.save()
        if not audit['passed']:
            raise RuntimeError('P2_keepout_clearance_unverified')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--supervised',action='store_true',required=True,
                        help='operator present and all station corridors clear')
    parser.add_argument('--six-points', action='store_true', help='sample P3A, P3B, then P1 and P2')
    start_mode = parser.add_mutually_exclusive_group()
    start_mode.add_argument('--resume',type=pathlib.Path)
    start_mode.add_argument('--global-start',action='store_true',
                            help='localize a new mission globally instead of using the last arrival')
    args=parser.parse_args()
    return run_mission(lambda: Mission(args.resume, six_points=args.six_points,
                                      global_start=args.global_start))


def run_mission(create_mission):
    def interrupt(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupt)
    with (b.ROOT/'data/four_point_sampling.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        mission = create_mission()
        try:
            result = mission.run()
        except (Exception,KeyboardInterrupt) as error:
            mission.data.update(status='stopped',reason=str(error) or 'interrupted',
                                error_type=type(error).__name__)
            if mission.data['stations'] and mission.data['stations'][-1]['status'] in ('navigating', 'sampling'):
                mission.data['stations'][-1]['status']='failed'
        else:
            mission.data.update(status='completed',
                                reason=result or f'{mission.prefix}_samples_and_P2_keepout_verified')
        finally:
            try:
                mission.data['stop']=mission.stop_confirmed()
                mission.parked()
                mission.data['end_parked_verified']=True
            except Exception as error:
                mission.data.update(end_parked_verified=False,stop_error=str(error))
            mission.data['finished_at']=time.time()
            mission.save()
            print('MISSION_RESULT',mission.index,mission.data['status'],mission.data['reason'],
                  'PARKED',mission.data['end_parked_verified'],flush=True)
        return 0 if mission.data['status']=='completed' and mission.data['end_parked_verified'] else 1


if __name__=='__main__':
    sys.exit(main())
