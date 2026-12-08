"""Explicit terrain/source/Unity deliverables, excluding caches and raw download duplicates."""
from pathlib import Path
import json,shutil,hashlib,zipfile,subprocess
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;REPO=LAB/'05-GitHub-Deploy' if (LAB/'05-GitHub-Deploy').exists() else LAB.parent;KIT=REPO/'toolkit';DEST=KIT/'15-Terrain-Adaptation';UNITY=LAB/'09-Unity-MuJoCo'
def read(p):return json.loads(Path(p).read_text(encoding='utf8'))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(json.dumps(d,ensure_ascii=False,indent=2).encode('utf8'))
terrain=read(BASE/'terrain-audit.json');stride=read(BASE/'native-audit.json');modes=read(BASE/'mode-native-audit.json');browser=read(BASE/'browser-report.json');unity=read(UNITY/'TerrainUnityCheck.json')
assert terrain['passed'] and stride['allPassedGeometryAndRolling'] and modes['allPassedGeometryAndRolling'] and browser['passed']
assert all(r['terrainRayHits']>0 and r['sourceWheelDifferenceM']<1e-5 for r in unity['cases'])
DEST.mkdir(parents=True,exist_ok=True)
selected=[*BASE.glob('*.py'),*BASE.glob('*.mjs'),BASE/'README.md',BASE/'export-scenes.html',BASE/'browser-test.html',BASE/'terrain-preview.png']
selected+=[BASE/n for n in ['terrain-audit.json','native-audit.json','stride-tests.json','mode-tests.json','mode-native-audit.json','browser-report.json','runtime-records.json.gz','mode-records.json.gz']]
selected+=[p for p in (BASE/'inputs').iterdir() if p.suffix in ['.py','.json','.txt']]
selected+=[BASE/'outputs'/(name+'.json') for name in ['flat-ground','hilly-terrain','obstacle-park','sandy-beach','urban-sidewalk','alternate-stride']]
for source in selected:
 target=DEST/source.relative_to(BASE);target.parent.mkdir(parents=True,exist_ok=True)
 if source.resolve()!=target.resolve():shutil.copy2(source,target)
for name,path in [('BuildTerrainScene.cs','Assets/Editor/BuildTerrainScene.cs'),('TerrainReferencePlayer.cs','Assets/Scripts/TerrainReferencePlayer.cs'),('TerrainUnityCheck.json','TerrainUnityCheck.json'),('manifest.json','Packages/manifest.json')]:
 target=DEST/'unity'/name;target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(UNITY/path,target)
# Updated audit helper is shared with older source folders.
shutil.copy2(LAB/'13-Interactive-Controller/audit_runtime.py',KIT/'13-Interactive-Controller/audit_runtime.py')
skill=Path.home()/'.codex/skills/wheeled-motion-retarget'
for p in skill.rglob('*'):
 if p.is_file() and p.suffix in ['.md','.yaml']:
  dest=KIT/'skill/wheeled-motion-retarget'/p.relative_to(skill);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest)
sources={'repository':'https://github.com/lilykko/kk','commit':'f8d7a28f50aaa1e34414f11aea97970ef6c3d855','license':'No explicit public license in source repository; team-authorized reuse; original attribution retained','files':[{'path':str(p.relative_to(REPO/'controller/scenes')).replace('\\','/'),'sha256':sha(p)} for p in sorted((REPO/'controller/scenes').rglob('*')) if p.is_file()]}
save(DEST/'scene-provenance.json',sources)
validation=read(REPO/'controller/validation.json');validation.update(version='0.5.0',previousValidationVersion='0.4.0',terrainReferences=terrain,currentStrideRuntime=stride,currentModeRuntime=modes,terrainBrowser=browser,unityTerrain=unity,sceneProvenance=sources,skillsSha256=sha(REPO/'controller/skills.json'),terrainHashes={p.name:sha(p) for p in (REPO/'assets/terrain').glob('*.json')},runtimeHashes={p.name:sha(p) for p in (REPO/'controller').glob('*.mjs')},validationClass='kinematic terrain references + conservative geometric runtime adaptation; no force-driven balance; arbitrary stairs/planning and soft-terrain dynamics unverified')
validation['notCompleted']=['arbitrary terrain route/foot-placement planning','torque-driven terrain balance','deformable sand physics','universal arbitrary-robot retargeting','real-world validation'];save(REPO/'controller/validation.json',validation)
# Unity project: ready scenes and exact dependencies, no Library/Temp/Logs/user preferences.
unityzip=REPO/'releases/roadrunner-unity-terrain-v0.5.0.zip';entries=[]
with zipfile.ZipFile(unityzip,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
 for folder in ['Assets','Packages','ProjectSettings']:
  for p in sorted((UNITY/folder).rglob('*')):
   if not p.is_file() or p.name in ['CrouchController.json','CrouchController.json.meta','BuildRobotScene.cs','BuildRobotScene.cs.meta','SharedTorqueController.cs','SharedTorqueController.cs.meta','RoadrunnerPhysics.unity','RoadrunnerPhysics.unity.meta'] or 'Tests' in p.parts:continue
   rel=str(p.relative_to(UNITY)).replace('\\','/');b=p.read_bytes();z.writestr(rel,b);entries.append({'path':rel,'bytes':len(b),'sha256':hashlib.sha256(b).hexdigest()})
 z.writestr('TerrainUnityCheck.json',(UNITY/'TerrainUnityCheck.json').read_bytes());z.writestr('MANIFEST.json',json.dumps({'version':'0.5.0','files':entries,'validation':'prescribed reference playback, not torque balancing'},indent=2));z.writestr('README.txt','Open this folder in Unity 2022.3.57f1c1. Open Assets/Scenes/stairs-up.unity and press Play. Other scenes: stairs-down, forest-slope, sidewalk-ramp. MuJoCo plugin mapping is [native x,native z,native y]. The reference player disables automatic engine stepping; this is NOT verified dynamic balance. No Unity Library/Temp/Logs or account/license data is included.')
# Rebuild standalone library from prior explicit file set, replacing canonical files.
old=REPO/'releases/roadrunner-interactive-library-v0.4.0.zip';new=REPO/'releases/roadrunner-interactive-library-v0.5.0.zip';files={}
if old.exists():
 with zipfile.ZipFile(old) as z:basenames=[row['path'] for row in json.loads(z.read('MANIFEST.json'))['files']]
 save(BASE/'release-inputs.json',basenames)
else:basenames=read(BASE/'release-inputs.json')
shutil.copy2(BASE/'release-inputs.json',DEST/'release-inputs.json')
for rel in basenames:
 p=REPO/rel
 if p.exists():files[rel]=p
source_glb=LAB/'12-Interactive-Motion-Plan/data/Quaternius-AnimationLibrary.glb'
if source_glb.exists():files['sources/Quaternius-AnimationLibrary.glb']=source_glb
for folder in [REPO/'controller',REPO/'assets/terrain',DEST,KIT/'skill/wheeled-motion-retarget']:
 for p in folder.rglob('*'):
  if p.is_file() and p.name!='release.json' and '__pycache__' not in p.parts:files[str(p.relative_to(REPO)).replace('\\','/')]=p
for name in ['interactive.html','interactive.css']:files[name]=REPO/name
manifest=[]
with zipfile.ZipFile(new,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
 for rel,p in sorted(files.items()):
  b=p.read_bytes()
  if rel=='interactive.html':b=b.replace(b'href="./index.html"',b'href="https://wangyueban1503-art.github.io/roadrunner-motion-demo/"')
  z.writestr(rel,b);manifest.append({'path':rel,'bytes':len(b),'sha256':hashlib.sha256(b).hexdigest()})
 z.writestr('index.html','<!doctype html><meta http-equiv="refresh" content="0;url=interactive.html">')
 z.writestr('README.md',(BASE/'README.md').read_bytes());z.writestr('requirements.txt','numpy==1.26.4\nscipy==1.13.1\nmujoco==3.8.0\n');z.writestr('serve.py',(LAB/'13-Interactive-Controller/serve.py').read_bytes());z.writestr('MANIFEST.json',json.dumps({'version':'0.5.0','files':manifest,'excluded':'Unity project delivered separately; no caches, installers, raw source archive duplicates or credentials'},indent=2))
save(REPO/'controller/release.json',{'version':'0.5.0','zip':new.name,'bytes':new.stat().st_size,'sha256':sha(new),'unityZip':unityzip.name,'unityBytes':unityzip.stat().st_size,'unitySha256':sha(unityzip)})
save(KIT/'manifest.json',{'version':'0.5.0','files':[{'path':str(p.relative_to(KIT)).replace('\\','/'),'sha256':sha(p),'bytes':p.stat().st_size} for p in sorted(KIT.rglob('*')) if p.is_file() and p.name!='manifest.json' and '__pycache__' not in p.parts],'runtime':'../controller/ and ../assets/terrain/ authoritative; Unity build/player in 15-Terrain-Adaptation/unity; ready project is separate ZIP.'})
print('Library',new.stat().st_size,'bytes; Unity',unityzip.stat().st_size,'bytes; all evidence passed',flush=True)
