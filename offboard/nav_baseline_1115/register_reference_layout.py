import json,time,baseline
old=baseline.BASE/'20261115_180351'/'manifest.json'
m=json.loads(old.read_text())
m.pop('physical_origin_invalidated_by_manual_reposition',None)
m.update(physical_origin_requires_reconfirmation_before_new_session=True,
 next_session_basis='At closure not confirmed; subsequently user confirmed two reference surfaces and realignment in new-layout reply',
 closure_metadata_corrected_at=time.time())
baseline.save(old,m)
r=baseline.session();p=r/'manifest.json';m=json.loads(p.read_text())
m.update(site_version='A_1115_refs_v2',physical_A_confirmation='user replied 布置完毕 to request for two stationary references and chassis center A facing B',site_layout_confirmed_at=time.time())
baseline.save(p,m)
p=r/'site.json';s=json.loads(p.read_text())
s.update(site_version='A_1115_refs_v2',allowed_region_from_A_m={'front':4.,'back':.5,'left':4.,'right':1.},
 physical_dimensions={'length_m':.30,'width_m':.26,'model_circumscribed_radius_m':.30,'source':'user onsite measurement including protrusions'},
 references={'source':'user confirms arranged as requested; nominal placements not independently surveyed',
 'front':{'nominal_x_m':2.2,'face':'towards A'},'left':{'nominal_y_m':1.,'face':'towards route'},
 'requested_min_height_m':.30,'requested_min_face_width_m':.40},
 alignment_confirmation='user 布置完毕',confirmed_at=time.time())
baseline.save(p,s);print('NEW_LAYOUT_REGISTERED',r)
