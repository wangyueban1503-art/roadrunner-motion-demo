"""Publish an explicit allow-list library bundle, not caches or entire lab copies."""
from pathlib import Path
import json,gzip,hashlib,shutil,zipfile,xml.etree.ElementTree as ET
import numpy as np
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;REPO=LAB/'05-GitHub-Deploy' if (LAB/'05-GitHub-Deploy').exists() else LAB.parent;KIT=REPO/'toolkit';DEST=KIT/'13-Interactive-Controller'
def read(p):return json.loads(Path(p).read_text(encoding='utf8'))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,obj):Path(p).write_bytes(json.dumps(obj,ensure_ascii=False,indent=2).encode('utf8'))
NEW=LAB/'14-Skating-Actions';NEWDEST=KIT/'14-Skating-Actions'
skilltests=read(NEW/'skills-tests.json');assert skilltests['passed']
skillnative=read(NEW/'native-audit.json');assert skillnative['allPassedGeometryAndRolling']
native=read(BASE/'native-audit.json');assert native['allPassedGeometryAndRolling']
browser=(BASE/'browser-rendered.html').read_text(encoding='utf8');assert '<pre id="result">PASS ' in browser
fits=[read(p) for p in sorted((REPO/'assets/motions/interactive').glob('cc0-*.json'))];assert len(fits)==8 and all(d['report']['passed'] for d in fits)
sources=read(BASE/'inputs/sources.json');audit=[]
for row in sources['clips']:
    p=BASE/'inputs'/row['file'];d=read(p);frames=d['frames'];times=np.array([f['time'] for f in frames]);rot=np.array([f['rotation'] for f in frames]);assert np.all(np.diff(times)>0);assert sha(p)==row['sha256'];assert np.isfinite(rot).all()
    audit.append({'animation':row['animation'],'samples':len(frames),'quaternionNormMaxError':float(abs(np.linalg.norm(rot,axis=1)-1).max()),'timeStrictlyIncreasing':True,'sha256':sha(p)})
save(BASE/'inputs/extraction-audit.json',{'clips':audit,'notes':['Jump_Start includes flight: preparation fit retains only source 0–0.183333333 s.','Human ankle-origin heights are support hypotheses, not measured robot contact.','Crouch_Idle source asymmetry does not define robot single-wheel support.']})
records=BASE/'runtime-records.json';record_archive=BASE/'runtime-records.json.gz'
if records.exists():record_archive.write_bytes(gzip.compress(records.read_bytes(),compresslevel=9,mtime=0))
skillrecords=NEW/'runtime-records.json';skillarchive=NEW/'runtime-records.json.gz'
if skillrecords.exists():skillarchive.write_bytes(gzip.compress(skillrecords.read_bytes(),compresslevel=9,mtime=0))
skills=read(REPO/'controller/skills.json');assert len(skills['clips'])==5 and all(c['report']['passed'] for c in skills['clips'])
library=read(REPO/'controller/library.json');validation={'schema':'interactive-library-validation/1','version':'0.4.0','date':'2026-12-08','sourceClipsAdded':7,'robotClipsAdded':8,'robotClipsTotal':len(library['clips'])+len(skills['clips']),'newSkillClips':5,'skillModeTests':skilltests,'newSkillNativeRuntime':skillnative,'newSkillVisual':read(NEW/'visual-tests.json'),'skillsSha256':sha(REPO/'controller/skills.json'),
 'controlResponse':read(BASE/'controls-tests.json'),'actionGraph':read(BASE/'stage1-report.json'),'geometryKernel':read(BASE/'geometry-tests.json'),'nativeRuntime':native,'visualConsistency':read(BASE/'visual-tests.json'),
 'browserInputs':{'passed':True,'checks':['keyboard press/release','continuous crouch amount','action request button','click target navigation','ground raycast click','blur clears keys and pauses','F facing lock/unlock','R continuous left/right skating','T held folded-leg glide','Y safe support swap','G body-shell floor contact and recovery']},
 'newClipFits':[d['report'] for d in fits],'recordingSha256':sha(record_archive),'librarySha256':sha(REPO/'controller/library.json'),
 'runtimeHashes':{p.name:sha(p) for p in (REPO/'controller').glob('*.mjs')},'validationClass':'kinematic-geometry-only; no physical balance or torque claim; flat ground only; finite tested inputs',
 'notCompleted':['terrain import/navigation meshes','arbitrary-robot retargeting','trained stabilization policy','real-world execution validation']}
save(REPO/'controller/validation.json',validation);save(REPO/'assets/motions/interactive/SOURCE-AND-LICENSE.json',sources)
DEST.mkdir(parents=True,exist_ok=True)
selected=[*BASE.glob('*.py'),*BASE.glob('*.mjs'),BASE/'README.md',BASE/'browser-test.html',record_archive]
selected += [BASE/name for name in ['native-audit.json','runtime-report.json','stage1-report.json','geometry-tests.json','visual-tests.json','controls-tests.json']]
for folder in ['inputs','outputs']:selected += [p for p in (BASE/folder).glob('*.json')]
for source in selected:
    dest=DEST/source.relative_to(BASE);dest.parent.mkdir(parents=True,exist_ok=True)
    if source.resolve()!=dest.resolve():shutil.copy2(source,dest)
newfiles=[*NEW.glob('*.py'),*NEW.glob('*.mjs'),NEW/'README.md',NEW/'source-analysis.json',NEW/'native-audit.json',NEW/'skills-tests.json',NEW/'visual-tests.json',skillarchive]
for folder in ['inputs','outputs']:newfiles += [p for p in (NEW/folder).iterdir() if p.suffix in ['.json','.txt'] and p.name!='single-support-source-tasks.json']
for source in newfiles:
    dest=NEWDEST/source.relative_to(NEW);dest.parent.mkdir(parents=True,exist_ok=True)
    if source.resolve()!=dest.resolve():shutil.copy2(source,dest)
skill=Path.home()/'.codex/skills/wheeled-motion-retarget'
for p in skill.rglob('*'):
    if p.is_file() and p.suffix in ['.md','.yaml']:
        dest=KIT/'skill/wheeled-motion-retarget'/p.relative_to(skill);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest)
readme=KIT/'README.md';text=readme.read_text(encoding='utf8')
if '13-Interactive-Controller' not in text:text=text.replace('\n','\n\n新增 v0.3：见 [可组合动作库与自由操控](13-Interactive-Controller/README.md)、[在线交互](../interactive.html) 和 [独立 ZIP](../releases/roadrunner-interactive-library-v0.4.0.zip)。原 v0.2 ZIP 与 A/B 实验继续保留。\n',1);readme.write_text(text,encoding='utf8')
# Canonical files occur once in Git. The standalone ZIP assembles only what it needs.
files={}
def add(p,relative):files[str(relative).replace('\\','/')]=Path(p)
for name in ['interactive.html','interactive.css']:add(REPO/name,name)
for p in (REPO/'controller').iterdir():
    if p.is_file() and p.name!='release.json':add(p,p.relative_to(REPO))
for name in ['three.module.min.js','three.core.min.js','addons/controls/OrbitControls.js','addons/loaders/GLTFLoader.js','addons/utils/BufferGeometryUtils.js']:add(REPO/'vendor'/name,Path('vendor')/name)
for p in (REPO/'vendor').glob('*LICENSE*'):add(p,p.relative_to(REPO))
add(REPO/'assets/Roadrunner-IROS.glb','assets/Roadrunner-IROS.glb');add(REPO/'assets/motions/catalog.json','assets/motions/catalog.json')
for p in (REPO/'assets/motions/interactive').glob('*.json'):add(p,p.relative_to(REPO))
for id in ['hdm05-01','hdm05-02','hdm05-04','hdm05-07']:add(REPO/f'assets/motions/processed/{id}.json',f'assets/motions/processed/{id}.json')
for entry in read(REPO/'assets/motions/catalog.json'):
    if entry.get('kinematicUrl'):
        p=REPO/entry['kinematicUrl'].removeprefix('./');add(p,p.relative_to(REPO))
add(REPO/'assets/motions/hdm05/LICENSE-AND-ATTRIBUTION.txt','assets/motions/hdm05/LICENSE-AND-ATTRIBUTION.txt')
for folder in [DEST,NEWDEST]:
    for p in folder.rglob('*'):
        if p.is_file() and '__pycache__' not in p.parts:add(p,p.relative_to(REPO))
for p in (KIT/'skill/wheeled-motion-retarget').rglob('*'):
    if p.is_file() and p.suffix in ['.md','.yaml']:add(p,p.relative_to(REPO))
for p in (KIT/'03-MuJoCo/meshes').glob('*.stl'):add(p,p.relative_to(REPO))
for name in ['Roadrunner-Shared.xml','robot-profile.json']:add(KIT/'07-Retarget-Pipeline/model'/name,Path('toolkit/07-Retarget-Pipeline/model')/name)
source_glb=LAB/'12-Interactive-Motion-Plan/data/Quaternius-AnimationLibrary.glb'
if not source_glb.exists():source_glb=REPO/'sources/Quaternius-AnimationLibrary.glb'
if source_glb.exists():add(source_glb,'sources/Quaternius-AnimationLibrary.glb')
entries=[];release=REPO/'releases/roadrunner-interactive-library-v0.4.0.zip'
with zipfile.ZipFile(release,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
    for relative,p in sorted(files.items()):
        data=p.read_bytes()
        if relative=='interactive.html':data=data.replace(b'href="./index.html"',b'href="https://wangyueban1503-art.github.io/roadrunner-motion-demo/"')
        z.writestr(relative,data);entries.append({'path':relative,'bytes':len(data),'sha256':hashlib.sha256(data).hexdigest()})
    z.writestr('index.html','<!doctype html><meta http-equiv="refresh" content="0;url=interactive.html"><a href="interactive.html">打开机器人自由操控</a>')
    z.writestr('README.md',(NEW/'README.md').read_text(encoding='utf8').replace('](../14-Skating-Actions/','](toolkit/14-Skating-Actions/'))
    z.writestr('requirements.txt','numpy==1.26.4\nscipy==1.13.1\nmujoco==3.8.0\n')
    z.writestr('serve.py',(BASE/'serve.py').read_text(encoding='utf8'))
    z.writestr('MANIFEST.json',json.dumps({'version':'0.4.0','files':entries,'excluded':'No browser profiles, virtualenvs, installers, account data, Git history, duplicate website copies or expanded test recordings.'},indent=2))
save(REPO/'controller/release.json',{'version':'0.4.0','zip':release.name,'sha256':sha(release),'bytes':release.stat().st_size,'files':len(entries)+5})
save(KIT/'manifest.json',{'version':'0.4.0','files':[{'path':str(p.relative_to(KIT)).replace('\\','/'),'bytes':p.stat().st_size,'sha256':sha(p)} for p in sorted(KIT.rglob('*')) if p.is_file() and p.name!='manifest.json' and '__pycache__' not in p.parts],
 'runtime':'../controller/ is authoritative; 04-Web-Demo/dist is the retained v0.2 snapshot. Original v0.2 ZIP is immutable; v0.3 is an independent library ZIP.'})
print('Release',release.stat().st_size,'bytes;',len(entries)+5,'files;', 'all native checks',native['allPassedGeometryAndRolling'],flush=True)
