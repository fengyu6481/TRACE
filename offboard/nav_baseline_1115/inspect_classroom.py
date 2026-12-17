import json,sys
import baseline as b
meta=json.loads((b.session()/'manifest.json').read_text())
rr=meta.get('robot_runtime')
print(b.remote_python('import pathlib,json,time; r=pathlib.Path('+repr(rr)+'); print(json.dumps(dict(now=time.time(),health=json.loads((r/"robot_health.json").read_text()),bridge={k:v for k,v in json.loads((r/"robot_bridge_health.json").read_text()).items() if k!="transport_timing"})))',timeout=20))
