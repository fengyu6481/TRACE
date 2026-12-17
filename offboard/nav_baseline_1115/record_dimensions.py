import baseline,json,time
r=baseline.session();p=r/'site.json';x=json.loads(p.read_text());x['physical_dimensions']={'length_m':.30,'width_m':.26,'source':'董卓 onsite measurement including protrusions','measured_at':time.time(),'model_circumscribed_radius_m':.30,'centered_rectangle_circumscribed_radius_m':(.15**2+.13**2)**.5};baseline.save(p,x);print('DIMENSIONS_RECORDED')
