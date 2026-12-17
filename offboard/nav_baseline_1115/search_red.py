"""Search P1, P2 and P3 for a colored block using the six-point motion baseline."""
import argparse
import math
import os
import pathlib
import sys

import cv2

from sample_four_points import Mission, NoFreshRgbd, can_review, inverse, read, residual, run_mission, transform
from deepseek_search_vision import MODEL, TARGETS, assess_station
from red_search_vision import CLEAR_NO_TARGET, UNOBSERVABLE, VISIBLE_TARGET

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))
from dashboard.search import EvidenceStore, INITIAL_TARGET_LOCATIONS

MEMORY_DB = pathlib.Path(__file__).resolve().parents[1] / 'data/trace_dashboard.sqlite3'

REGIONS = (('P1', 'P1A', 'P1B'), ('P2', 'P2A', 'P2B'), ('P3', 'P3A', 'P3B'))


def load_vision_api_key():
    key = os.environ.get('DEEPSEEK_API_KEY', '').strip()
    if key:
        return key
    path = pathlib.Path.home() / '.config/trace/deepseek_api_key'
    try:
        return path.read_text(encoding='utf-8').strip()
    except FileNotFoundError:
        return ''


def load_search_order(store, target, map_id):
    valid = {region for region, _, _ in REGIONS}
    event = store.latest(target, map_id)
    if event and event.get('region_id') in valid:
        memory = dict(source='observed', region=event['region_id'], event_id=event['id'])
    else:
        initial = store.initial_location(target, map_id)
        memory = (dict(source='manual_initialization', region=initial)
                  if initial in valid else dict(source='none', region=None))
    return sorted(REGIONS, key=lambda entry: entry[0] != memory['region']), memory


class NavigationFailed(RuntimeError):
    """A station had no successful navigation result after recovery."""


class RedSearch(Mission):
    search_geometry = True
    capture_frame_count = 3

    def __init__(self, parked_start=False, start_site=None, start_yaw=None, target='red'):
        super().__init__(six_points=True, global_start=True)
        self.parked_start = parked_start
        self.relaxed_search_match = start_site is not None
        self.start_site = start_site
        self.start_yaw = start_yaw
        self.prefix = 'red_search'
        self.target = target
        self.store = EvidenceStore(MEMORY_DB, recover=False)
        self.store.initialize_locations(self.meta['map_id'], INITIAL_TARGET_LOCATIONS)
        self.regions, memory = self.ordered_regions()
        self.map_from_site = inverse(self.meta['site_from_map'])
        self.vision_api_key = load_vision_api_key()
        self.data.update(target=target, memory_used=memory, vision_model=MODEL, region_order=[region for region, _, _ in self.regions],
                         route=[point for _, main, backup in self.regions for point in (main, backup)],
                         route_kind='candidate_points', region_results={})
        if start_site is not None:
            yaw = self.start_yaw if self.start_yaw is not None else self.meta['site_from_map'][2]
            self.data['operator_start_site_prior'] = [*start_site, yaw]
        self.save()

    def ordered_regions(self):
        return load_search_order(self.store, self.target, self.meta['map_id'])

    def save_confirmation(self, found):
        image = cv2.imread(found['image'])
        if image is None:
            raise RuntimeError('confirmation_image_unreadable')
        encoded, jpeg = cv2.imencode('.jpg', image)
        if not encoded:
            raise RuntimeError('confirmation_jpeg_encoding_failed')
        event_id = f'search-{self.token}'
        event = dict(id=event_id, task_id=self.token, target=self.target,
                     map_version=self.meta['map_id'], region_id=found['region'],
                     point_id=found['point'], stamp=found['stamp'], state=VISIBLE_TARGET,
                     reason=found['reason'])
        self.store.append(event, jpeg.tobytes())
        return event_id

    def fit(self, label, prior=None, foreground=None, corroborate=None):
        if label == 'start' and self.start_site is not None:
            prior = transform(self.map_from_site, self.data['operator_start_site_prior'])
            try:
                return super().fit(label, prior)
            except RuntimeError as error:
                if str(error) != 'parked_scan_ranges_disagree':
                    raise
                self.data['startup_range_disagreement_proof'] = self.data['last_scan_proof']
                self.save()
                return super().fit('start_narrow', prior, search_radius=(.14, .14, .20))
        if label == 'start' and self.parked_start:
            live = self.ready()
            previous = self.previous_arrival()
            prior = live
            if previous is not None:
                delta = residual(live, previous)
                if delta['position_m'] <= .10 and delta['yaw_rad'] <= math.radians(5):
                    prior = previous
            return super().fit('start_parked', prior, self.nearest_region_center(prior), corroborate=prior)
        try:
            return super().fit(label, prior, foreground, corroborate)
        except RuntimeError as error:
            if label != 'start' or str(error) != 'parked_scan_localization_failed':
                raise
            report = read(pathlib.Path(self.data['last_scan_proof']))
            near = report['results']['4.0']['pose']
            far = report['results']['8.0']['pose']
            agreement = residual(near, far)
            if agreement['position_m'] > .15 or agreement['yaw_rad'] > math.radians(8):
                raise
            # Agreeing global candidates seed a fresh bounded scan fit. The
            # existing local qualification determines whether motion can start.
            self.data['start_relocalization'] = dict(global_proof=self.data['last_scan_proof'],
                                                     near=near, far=far, agreement=agreement)
            self.save()
            return super().fit('start_local', near, self.nearest_region_center(near))

    def sample_station(self, point, visit, label, path, observation_pose=None):
        goal = read(path)
        if not can_review(goal):
            reason = visit.get('arrival_reason') or goal.get('error') or 'station_not_reached'
            visit.update(status='failed', observation_state='NAVIGATION_FAILED', observation_reason=reason)
            self.save()
            raise NavigationFailed(reason)

        observation = {}

        def assess(folder):
            rows = [read(frame) for frame in sorted(folder.glob('frame_*.json'))]
            observation.clear()
            observation.update(assess_station(rows, self.vision_api_key, self.target))
            visit.setdefault('observation_batches', []).append(dict(folder=str(folder), **observation))
            self.save()
            return (observation['state'] != UNOBSERVABLE
                    or observation['reason'] == 'white_support_fully_hidden')

        try:
            super().sample_station(point, visit, label, path, assess=assess)
        except NoFreshRgbd as error:
            observation = dict(state=UNOBSERVABLE, reason=str(error))
            visit['status'] = 'unobserved'

        visit.update(observation_state=observation['state'],
                     observation_reason=observation['reason'], observation=observation)
        self.save()
        print('OBSERVATION', point['id'], observation['state'], observation['reason'], flush=True)

    def run(self):
        points, _, proof, pose = self.prepare_route()
        plan = [(region, (main, backup)) for region, main, backup in self.regions]
        return self.search_regions(points, proof, pose, plan)

    def search_regions(self, points, proof, pose, plan):
        by_id = {point['id']: point for point in points}
        results = self.data['region_results']
        found = None
        for region, views in plan:
            for point_id in views:
                if proof is not None:
                    self.refresh(proof)
                proof, pose = self.station(by_id[point_id], pose)
                visit = self.data['stations'][-1]
                state = visit['observation_state']
                results[region] = dict(point=point_id, state=state, reason=visit['observation_reason'])
                self.save()
                if state == VISIBLE_TARGET:
                    found = dict(region=region, point=point_id, **visit['observation'])
                if state != UNOBSERVABLE or visit['observation_reason'] != 'white_support_fully_hidden':
                    break
            if found:
                break

        if any(visit['id'] == 'P2B' for visit in self.data['stations']):
            self.audit_p2b()
        if found:
            self.data['memory_event_id'] = self.save_confirmation(found)
            self.data['found'] = found
            self.save()
            return 'found'
        self.data['unknown_regions'] = [region for region, result in results.items()
                                        if result['state'] != CLEAR_NO_TARGET]
        return 'unconfirmed' if self.data['unknown_regions'] else 'not_found'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--supervised', action='store_true', required=True,
                        help='operator present and station corridors clear')
    parser.add_argument('--target', choices=TARGETS, default='red')
    parser.add_argument('--start-yaw-deg', type=float,
                        help='site-frame starting yaw in degrees when --start-site is used')
    start_mode = parser.add_mutually_exclusive_group()
    start_mode.add_argument('--start-site', nargs=2, type=float, metavar=('X', 'Y'))
    start_mode.add_argument('--parked-start', action='store_true',
                        help='start a new search from the active, continuously localized parked pose')
    args = parser.parse_args()
    if args.start_site is not None and not all(map(math.isfinite, args.start_site)):
        parser.error('--start-site requires finite coordinates')
    if args.start_yaw_deg is not None and not math.isfinite(args.start_yaw_deg):
        parser.error('--start-yaw-deg must be finite')
    if args.start_yaw_deg is not None and args.start_site is None:
        parser.error('--start-yaw-deg requires --start-site')
    if not load_vision_api_key():
        parser.error('set DEEPSEEK_API_KEY or configure ~/.config/trace/deepseek_api_key in TRACE-Humble')
    return run_mission(lambda: RedSearch(parked_start=args.parked_start, start_site=args.start_site,
                                         start_yaw=math.radians(args.start_yaw_deg)
                                         if args.start_yaw_deg is not None else None,
                                         target=args.target))


if __name__ == '__main__':
    raise SystemExit(main())
