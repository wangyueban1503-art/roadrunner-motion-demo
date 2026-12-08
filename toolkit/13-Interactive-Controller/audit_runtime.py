"""Independent native MuJoCo geometry audit of the actual browser-controller output."""
from pathlib import Path
import json,gzip,sys,numpy as np,mujoco
BASE=Path(sys.argv[sys.argv.index('--records-dir')+1]) if '--records-dir' in sys.argv else Path(__file__).resolve().parent;LAB=BASE.parent;MODEL=LAB/'07-Retarget-Pipeline/model/Roadrunner-Shared.xml'
if not MODEL.exists():MODEL=BASE/'model/Roadrunner-Shared.xml'
M=mujoco.MjModel.from_xml_path(str(MODEL));D=mujoco.MjData(M);P=json.loads((MODEL.parent/'robot-profile.json').read_text())
G=M.geom('ground').id;H=[M.geom(f'hull_{i:02d}').id for i in range(9)];W=[M.geom(s+'_tire_contact').id for s in ['L','R']];WB=[M.body(s+'_05_Wheel').id for s in ['L','R']];PAIRS=[(H[a],H[b]) for a,b in P['collisionPairs']];J=[6,7,8,9,11,12,13,14]
recordname=sys.argv[sys.argv.index('--records')+1] if '--records' in sys.argv else 'runtime-records.json.gz'
reportname=sys.argv[sys.argv.index('--report')+1] if '--report' in sys.argv else 'native-audit.json'
records=json.loads((BASE/recordname).read_text(encoding='utf8')) if not recordname.endswith('.gz') else json.loads(gzip.decompress((BASE/recordname).read_bytes()));report={'schema':'controller-native-audit/1','rate':120,'scope':'9 CAD convex envelopes, 24 non-neighbour pairs, original assembly exclusions. No mj_step, torque or physical balance claim.','cases':{}}
for case in records:
    f=case['frames'];q=np.array([x['q'] for x in f]);t=np.array([x['t'] for x in f]);v=np.gradient(q,t,axis=0);a=np.gradient(v,t,axis=0);jerk=np.gradient(a,t,axis=0);wheels=[];axes=[];minfloor=1;minself=1;maxgap=0;limits=0;minair=1
    for pose,frame in zip(q,f):
        D.qpos[:]=pose;mujoco.mj_kinematics(M,D);mujoco.mj_comPos(M,D);gaps=np.array([mujoco.mj_geomDistance(M,D,G,g,.3,None) for g in W]);floor=min(mujoco.mj_geomDistance(M,D,G,g,.3,None) for g in H);clear=min(mujoco.mj_geomDistance(M,D,x,y,.03,None) for x,y in PAIRS)
        minfloor=min(minfloor,float(floor));minself=min(minself,float(clear));contact=np.array(frame['contact'],bool)
        if contact.any():maxgap=max(maxgap,float(abs(gaps[contact]).max()))
        else:minair=min(minair,float(gaps.min()))
        wheels.append(D.xpos[WB].copy());axes.append(D.xmat[WB].reshape(2,3,3)[:,:,0].copy())
        limits=max(limits,max(max(M.jnt_range[j,0]-pose[j],pose[j]-M.jnt_range[j,1],0) for j in J))
    # Backward displacement matches the runtime's actual no-side-slip check.
    wheels=np.array(wheels);axes=np.array(axes);vel=np.diff(wheels,axis=0)/np.diff(t)[:,None,None];cs=np.array([x['contact'] for x in f])[1:];side=np.abs(np.sum(vel*axes[1:],axis=2));slip=float(side[cs].max()) if cs.any() else 0
    row={'frames':len(f),'floorGapMinM':minfloor,'selfClearanceMinM':minself,'supportGapMaxM':maxgap,'lateralSpeedMaxMps':slip,'jointLimitExcessRad':float(limits),'flightGapMinM':None if minair==1 else minair,
      'jointSpeedMaxRadps':float(abs(v[:,J]).max()),'jointAccelerationMaxRadps2':float(abs(a[:,J]).max()),'jointJerkP99Radps3':float(np.percentile(abs(jerk[:,J]),99)),
      'guardedFrames':sum(x['guard'] for x in f),'passedGeometry':minfloor>=-.0002 and minself>=-.0002 and maxgap<.0026 and limits<1e-7,'passedRolling':slip<.0355}
    report['cases'][case['name']]=row;print(case['name'],row,flush=True)
report['allPassedGeometryAndRolling']=all(r['passedGeometry'] and r['passedRolling'] for r in report['cases'].values());(BASE/reportname).write_text(json.dumps(report,indent=2),encoding='utf8')
