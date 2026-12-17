"""Install the 20 cm forbidden zones around every observation region.

User rule: each observation region is surrounded by a 20 cm radius keepout.
Stored as a 40x40 cm axis-aligned square (the conservative bound of that circle).

bounded_map injects these zones into the occupancy array it publishes, so the
planner treats them as lethal. The zones live in the odom frame of the current
anchor epoch, exactly like the existing site polygon.

Restarting the localization group reloads bounded_map. The static map->odom
transform is baked into the launch file, so the localization result survives.
"""
import argparse, json, math, pathlib, time
import baseline as b

ZONES = [
    ('P1', [1.0, 3.0], 0.20),
    ('P2', [2.5, 2.0], 0.20),
]


def comp(a, p):
    c, s = math.cos(a[2]), math.sin(a[2])
    return [a[0]+c*p[0]-s*p[1], a[1]+s*p[0]+c*p[1], math.atan2(math.sin(a[2]+p[2]), math.cos(a[2]+p[2]))]


def inv(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return [-c*a[0]-s*a[1], s*a[0]-c*a[1], -a[2]]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--apply', action='store_true')
    ap.add_argument('--restart', action='store_true', help='restart localization+navigation groups')
    args = ap.parse_args()

    r = b.session()
    m = json.loads((r/'manifest.json').read_text(encoding='utf-8'))
    so = m['current_site_from_odom']

    health = json.loads(b.remote('cat '+m['robot_runtime']+'/robot_health.json;'))
    gate = health['last']['/trace/gate_state']
    motors = health['last']['/ros_robot_controller/set_motor']['motor_rps']
    cmd = health['last']['/trace/driver_cmd']
    if abs(time.time()-health['stamp']) > 3:
        raise SystemExit('robot health is stale, refusing to touch the region file')
    if gate['armed'] or any(abs(v) > 1e-9 for _, v in motors) or any(abs(cmd[k]) > 1e-9 for k in ('linear_x', 'linear_y', 'angular_z')):
        raise SystemExit('robot is not parked, refusing to continue')

    zones = []
    print('%-4s %-14s %-30s %s' % ('id', 'site centre', 'odom pose', 'half size'))
    for name, centre, half in ZONES:
        pose = comp(inv(so), [centre[0], centre[1], 0.0])
        z = dict(id=name+'_region_planning_keepout', pose=pose, half_size=[half, half],
                 site_center=centre,
                 site_square=[centre[0]-half, centre[1]-half, centre[0]+half, centre[1]+half],
                 basis='user rule 2026-11-25: 20 cm radius forbidden zone around each observation region; '
                       'stored as the enclosing 40x40 cm square. Not a sensed obstacle.',
                 registered_at=time.time(), session_id=m['session_id'])
        zones.append(z)
        print('%-4s %-14s (%7.4f, %7.4f, %6.3f)   %.2f' % (
            name, '(%.2f, %.2f)' % (centre[0], centre[1]), pose[0], pose[1], pose[2], half))

    config = b.ROOT/'autonomy_region.json'
    region = json.loads(config.read_text())
    print('\nexisting keepouts:', len(region.get('navigation_keepouts_odom', [])))
    if not args.apply:
        print('(dry run)')
        return

    b.save(r/('region_before_keepouts_'+time.strftime('%Y%m%d_%H%M%S')+'.json'), region)
    region['navigation_keepouts_odom'] = zones
    b.save(config, region)
    b.remote_python("import pathlib;p=pathlib.Path('/home/ubuntu/ros2_ws/src/trace/autonomy_region.json');"
                    "p.write_text("+repr(json.dumps(region, ensure_ascii=False, indent=2))+")")
    b.save(r/'navigation_keepouts.json', dict(zones=zones, site_from_odom=so, written_at=time.time()))
    print('region updated on both sides')

    if args.restart:
        for name in ('navigation', 'localization'):
            b.end_group(name)
            print('stopped', name)
        time.sleep(3)
        lp = m.get('localization_launch') or (r/'P1A_localization.launch.py')
        np_ = m.get('navigation_launch') or (r/'current_epoch_navigation.launch.py')
        b.spawn('localization', ['ros2', 'launch', str(lp)])
        b.spawn('navigation', ['ros2', 'launch', str(np_)])
        print('respawned localization + navigation')

    print(json.dumps(dict(zones=len(zones), site_from_odom=so, no_motion=True), ensure_ascii=False))


if __name__ == '__main__':
    main()
