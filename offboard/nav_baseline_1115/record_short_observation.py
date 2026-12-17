import json
import baseline
r=baseline.session();goals=sorted(r.glob('goal_*_short_05_fixed_references')) or sorted(r.glob('goal_*_short_03_clock_fixed')) or sorted(r.glob('goal_*_short_03_true_A'));goal=goals[-1];p=goal/'result.json';x=json.loads(p.read_text())
x.update(independent_forward_motion_m=.25,independent_longitudinal_goal_error_m=.05,
         independent_heading_observation='user measured 25cm from A and reported no heading deviation',
         independent_lateral_error_m=None,independent_yaw_error=None,
         independent_observation_source='董卓 onsite tape measurement after disarm; chassis left at stop position',
         short_distance_stage_passed=True)
baseline.save(p,x);print('SHORT_ONSITE_25CM_RECORDED')
