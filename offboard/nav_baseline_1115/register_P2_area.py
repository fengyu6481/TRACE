"""Register the P1B retreat and the new P2 observation region (P2, P2A, P2B).

Pure file work: no node is started, no motion is commanded.
Transforms are derived from the retained same-epoch site anchor.
"""
import argparse, json, math, pathlib, time

BASE = pathlib.Path('/mnt/e/robot engineer/TRACE/offboard/data/nav_baseline_1115')
CANON = BASE/'20261120_102135_laboratory_observation/observation_points/site_coordinates'
REGISTRY = pathlib.Path('/mnt/e/robot engineer/TRACE/offboard/data/observation_points_current.json')
FRAME = 'laboratory_upright_c74f2917b9ee'


def comp(a, p):
    c, s = math.cos(a[2]), math.sin(a[2])
    return [a[0]+c*p[0]-s*p[1], a[1]+s*p[0]+c*p[1], math.atan2(math.sin(a[2]+p[2]), math.cos(a[2]+p[2]))]


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return [-c*a[0]-s*a[1], s*a[0]-c*a[1], -a[2]]


def session_dir():
    return pathlib.Path((BASE/'active_session.txt').read_text().strip())


def dist(a, b):
    return math.dist(a[:2], b[:2])


def backup(p, tag):
    if p.exists():
        b = p.with_suffix(p.suffix+'.before_'+tag)
        if not b.exists():
            b.write_text(p.read_text(encoding='utf-8'), encoding='utf-8')
        return str(b.name)
    return None


def dump(p, value):
    p.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding='utf-8')


POINTS = {
    'P1B': dict(site=[1.95, 3.0], heading=180.0, region='P1', region_center=[1.0, 3.0],
                role='paired side observation pose for P1',
                note='2026-11-25: retreated from site (1.5,3.0,180deg) to (1.95,3.0,180deg); '
                     'clearance to the P1 target edge rises from 0.35 m to 0.80 m, above the '
                     '0.32 m chassis obstacle-stop distance plus 0.24 m inflation.'),
    'P2': dict(site=[2.5, 2.0], heading=None, region=None, region_center=None,
               role='P2 target observation region', nav_goal=False,
               note='2026-11-25: new observation region registered by user.'),
    'P2A': dict(site=[2.5, 3.0], heading=None, region='P2', region_center=[2.5, 2.0],
                role='primary observation pose for P2 (faces P2)',
                note='2026-11-25: new pose; heading is set to look from +y toward the P2 centre.'),
    'P2B': dict(site=[2.5, 1.0], heading=None, region='P2', region_center=[2.5, 2.0],
                role='paired observation pose for P2 (faces P2)',
                note='2026-11-25: new pose; heading is set to look from -y toward the P2 centre.'),
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--apply', action='store_true', help='write files; otherwise dry run only')
    args = ap.parse_args()

    r = session_dir()
    m = json.loads((r/'manifest.json').read_text(encoding='utf-8'))
    sa = m['site_from_map']              # p_site = sa (*) p_map
    mfo = m['fixed_local_map_anchor']    # p_map  = mfo (*) p_odom
    print('session      =', r.name)
    print('map_id       =', m['map_id'])
    print('session_id   =', m['session_id'])

    def site2map(sp):
        return comp(inv(sa), sp)

    # sanity: reproduce the stored P1A map pose exactly
    chk = site2map([1.0, 2.0, math.pi/2])
    ref = json.loads((r/'observation_points/P1A.json').read_text(encoding='utf-8'))
    err = dist(chk, ref['pose'])
    print('\n[anchor check] P1A site->map deviates %.2e m from stored pose' % err)
    if err > 1e-9:
        raise SystemExit('anchor does not reproduce P1A; refusing to write')

    rows = []
    for pid, spec in POINTS.items():
        cx, cy = spec['site']
        if spec['heading'] is None:
            if spec['region_center']:
                hd = math.degrees(math.atan2(spec['region_center'][1]-cy, spec['region_center'][0]-cx))
            else:
                hd = None
        else:
            hd = spec['heading']
        yaw = 0.0 if hd is None else math.radians(hd)
        site_pose = [cx, cy, yaw]
        pose = site2map(site_pose)
        odom = comp(inv(mfo), pose)
        back = comp(sa, pose)
        rows.append((pid, site_pose, pose, odom, dist(back, site_pose), hd, spec))
        print('\n[%s] site=(%.2f, %.2f) yaw=%s' % (pid, cx, cy, 'n/a' if hd is None else '%.1f deg' % hd))
        print('   map  = (%.6f, %.6f, %.6f)' % tuple(pose))
        print('   odom = (%.6f, %.6f, %.6f)' % tuple(odom))
        print('   round-trip deviation = %.2e m' % dist(back, site_pose))

    # geometric gates
    print('\n[geometry]')
    ok = True
    # user rule: a forbidden zone of 20 cm radius around every observation region
    box = {'P1': ([1.0, 3.0], [0.20, 0.20]), 'P2': ([2.5, 2.0], [0.20, 0.20])}
    for pid, site_pose, pose, odom, rt, hd, spec in rows:
        x, y = site_pose[0], site_pose[1]
        wall = min(x, 3.0-x, y, 4.0-y)
        tgt = ''
        for name, (c, h) in box.items():
            gx = max(abs(x-c[0])-h[0], 0.0)
            gy = max(abs(y-c[1])-h[1], 0.0)
            edge = math.hypot(gx, gy)
            if name == (spec['region'] or ''):
                tgt = '%s 边缘 %.3f m' % (name, edge)
                if edge < 0.48:
                    ok = False
        flag = '' if wall >= 0.48 else '  <-- 离墙不足'
        print('  %-4s 离墙最小 %.3f m  %s%s' % (pid, wall, tgt, flag))
        if wall < 0.48:
            ok = False
    if not ok:
        print('  !! 有位置低于 0.48 m 余量，请确认')
    else:
        print('  全部满足 0.48 m 余量')

    if not args.apply:
        print('\n(dry run, nothing written; add --apply)')
        return

    tag = time.strftime('%Y%m%d_%H%M%S')
    for pid, site_pose, pose, odom, rt, hd, spec in rows:
        nav_goal = spec.get('nav_goal', True)
        sess = dict(id=pid, region=spec['region'], region_site_center=spec['region_center'],
                    site_pose=site_pose, pose=pose, odom_pose=odom, frame='map',
                    map_id=m['map_id'], session_id=m['session_id'],
                    site_anchor_version=FRAME, registered_at=time.time(),
                    navigation_goal=nav_goal, navigation_verified=False,
                    independent_metric_calibration=False, arrival_view_verified=False,
                    source='user specified site coordinates transformed through the retained same-epoch site anchor',
                    last_visit=None, last_visit_navigation_passed=False,
                    verification_scope='one current-epoch autonomous Nav2 arrival pending',
                    pose_update_note=spec['note'])
        p = r/'observation_points'/(pid+'.json')
        b = backup(p, 'P2_area_'+tag)
        dump(p, sess)
        print('wrote %s%s' % (p, '  (backup %s)' % b if b else ''))

        c = dict(id=pid, frame=FRAME, pose=site_pose if hd is not None else [site_pose[0], site_pose[1]],
                 coordinate_m=[site_pose[0], site_pose[1]],
                 point_type='robot_observation_pose' if nav_goal else 'observation_region_reference',
                 role=spec['role'], heading_deg=hd,
                 coordinate_source='user specified in the upright physical rectangle',
                 map_binding_verified=False, independent_metric_calibration=False,
                 navigation_verified=False, visibility_verified=False,
                 motion_permitted=False, registered_at=time.time(),
                 current_epoch_map_binding=dict(map_id=m['map_id'], session_id=m['session_id'],
                                                pose=pose,
                                                runtime_record=str(p),
                                                validity='same continuous odometry epoch only'),
                 last_visit_navigation_passed=False, pose_history_note=spec['note'])
        pc = CANON/(pid+'.json')
        bc = backup(pc, 'P2_area_'+tag)
        dump(pc, c)
        print('wrote %s%s' % (pc, '  (backup %s)' % bc if bc else ''))

    # canonical aggregated registry, rebuilt from the per-point files
    order = ['P1', 'P1A', 'P1B', 'P2', 'P2A', 'P2B']
    reg_path = CANON/'observation_points.json'
    backup(reg_path, 'P2_area_'+tag)
    reg = json.loads(reg_path.read_text(encoding='utf-8'))
    pts = []
    for pid in order:
        f = CANON/(pid+'.json')
        if not f.exists():
            print('  (skip %s: no canonical record)' % pid)
            continue
        d = json.loads(f.read_text(encoding='utf-8'))
        e = dict(id=pid, canonical_record=str(f), coordinate_m=d['coordinate_m'],
                 point_type=d['point_type'], role=d['role'],
                 navigation_goal=d['point_type'] == 'robot_observation_pose')
        if d.get('heading_deg') is not None:
            e['heading_deg'] = d['heading_deg']
        pts.append(e)
    reg['points'] = pts
    reg['updated_at'] = time.time()
    dump(reg_path, reg)
    print('wrote %s (%d points)' % (reg_path, len(pts)))

    # legacy aggregate with map binding for the live session
    backup(REGISTRY, 'P2_area_'+tag)
    cur = json.loads(REGISTRY.read_text(encoding='utf-8'))
    by = {p[0]: p for p in rows}
    newpts = []
    for e in pts:
        pid = e['id']
        item = dict(id=pid, coordinate_m=e['coordinate_m'], heading_deg=e.get('heading_deg'),
                    navigation_goal=e['navigation_goal'], role=e['role'])
        if pid in by:
            item['current_map_pose'] = by[pid][2]
            item['odom_pose'] = by[pid][3]
        else:
            item['current_map_pose'] = None
        newpts.append(item)
    cur['points'] = newpts
    cur['map_id'] = m['map_id']
    cur['session_id'] = m['session_id']
    cur['updated_at'] = time.time()
    cur['coordinate_scope'] = 'user specified physical upright rectangle coordinates; rebound to the current epoch through the retained site anchor'
    dump(REGISTRY, cur)
    print('wrote %s (%d points)' % (REGISTRY, len(newpts)))

    print('\n[done] files written; no node restarted, no motion commanded')


if __name__ == '__main__':
    main()
