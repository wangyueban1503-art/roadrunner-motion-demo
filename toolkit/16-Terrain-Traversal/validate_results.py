from pathlib import Path
import json
B=Path(__file__).resolve().parent;d=json.loads((B/'runtime-tests.json').read_text(encoding='utf8'));c=d['cases'];native=json.loads((B/'native-audit.json').read_text(encoding='utf8'))
assert len(c)==12 and native['passed']
for name,kind in [('stairs-up','step-up'),('stairs-down','step-down')]:
 assert len([e for e in c[name]['events'] if e['type']==kind])==3 and c[name]['blocked']==0 and c[name]['motorBlocks']==0
for name in ['jump-moving','jump-diagonal','jump-coast']:assert c[name]['airTravelM']>.15 and c[name]['blocked']==0
assert c['jump-still']['airTravelM']<.015
assert any(e['type']=='auto-jump' for e in c['auto-hop']['events']) and c['auto-hop']['end'][1]>.9 and c['auto-hop']['blocked']==0 and c['auto-hop']['target'] is None
for name in ['high-obstacle','wide-obstacle']:assert c[name]['blocked']>0 and not c[name]['events'] and c[name]['end'][1]<.58
assert c['different-step']['end'][0]>.85 and c['different-step']['blocked']==0
assert len(c['step-stop']['events'])==1 and c['step-stop']['target'] is None and c['step-stop']['end'][0]<2
assert len([e for e in c['round-trip']['events'] if e['type']=='step-up'])==3 and len([e for e in c['round-trip']['events'] if e['type']=='step-down'])==3 and c['round-trip']['blocked']==0
assert all(row['maxRootFrameStepM']<.006 for row in c.values())
d['passed']=True;d['validation']='kinematic runtime behaviour and native geometry only';(B/'runtime-tests.json').write_bytes(json.dumps(d,indent=2).encode());print('Passed: 12 behaviour cases plus native geometry/rolling audit')
