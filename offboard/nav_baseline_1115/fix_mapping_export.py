"""Keep unknown PGM pixels unknown and preserve the measured map origin."""
import hashlib,json,pathlib,shutil,time,yaml
import baseline as b
r=b.session();meta=json.loads((r/'manifest.json').read_text());mp=pathlib.Path(meta['reference_manifest']).parent
g=json.loads((mp/'raw_grid.json').read_text());path=mp/'map.yaml'
shutil.copy2(path,mp/'map_before_export_fix.yaml.bak')
params=yaml.safe_load(path.read_text());previous=dict(params)
params.update(free_thresh=.196,origin=[*g['origin'],0.]);path.write_text(yaml.safe_dump(params,sort_keys=False))
b.save(mp/'export_fix.json',dict(at=time.time(),previous=previous,current=params,
    reason='PGM unknown=205 has occupancy 50/255=0.196078; default free threshold0.25 incorrectly reloads unknown as free; use0.196. YAML origin rounded to0.01m; preserve measured origin.',
    occupancy_pixels_unchanged=True))
m=json.loads((mp/'manifest.json').read_text());m['hashes']['map.yaml']=hashlib.sha256(path.read_bytes()).hexdigest();m['export_fix']=str(mp/'export_fix.json');b.save(mp/'manifest.json',m)
print('MAP_EXPORT_FIXED_WITHOUT_CHANGING_OCCUPANCY',flush=True)
