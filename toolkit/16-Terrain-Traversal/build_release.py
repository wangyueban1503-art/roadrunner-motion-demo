from pathlib import Path
import json,hashlib,zipfile,shutil
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;REPO=LAB/'05-GitHub-Deploy' if (LAB/'05-GitHub-Deploy').exists() else LAB.parent;KIT=REPO/'toolkit';DEST=KIT/'16-Terrain-Traversal'
def read(p):return json.loads(Path(p).read_text(encoding='utf8'))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def save(p,d):p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes(json.dumps(d,ensure_ascii=False,indent=2).encode('utf8'))
runtime=read(BASE/'runtime-tests.json');native=read(BASE/'native-audit.json');browser=read(BASE/'browser-report.json');assert runtime['passed'] and native['passed'] and browser['passed']
DEST.mkdir(parents=True,exist_ok=True)
for p in [*BASE.glob('*.py'),*BASE.glob('*.mjs'),BASE/'README.md',BASE/'browser-test.html',BASE/'runtime-tests.json',BASE/'native-audit.json',BASE/'browser-report.json',BASE/'runtime-records.json.gz',BASE/'traversal-preview.png']:
 target=DEST/p.name
 if p.resolve()!=target.resolve():shutil.copy2(p,target)
skill=Path.home()/'.codex/skills/wheeled-motion-retarget'
for p in skill.rglob('*'):
 if p.is_file() and p.suffix in ['.md','.yaml']:
  dest=KIT/'skill/wheeled-motion-retarget'/p.relative_to(skill);dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(p,dest)
validation=read(REPO/'controller/validation.json');validation.update(version='0.6.0',previousValidationVersion='0.5.0',freeTraversal=runtime,freeTraversalNative=native,freeTraversalBrowser=browser,traversalProfileSha256=sha(REPO/'assets/terrain/traversal-profile.json'),runtimeHashes={p.name:sha(p) for p in (REPO/'controller').glob('*.mjs')},validationClass='kinematic interactive traversal, limited heightfield/AABB cases and sources tested; no force-driven balancing or arbitrary climbing claim');save(REPO/'controller/validation.json',validation)
old=REPO/'releases/roadrunner-interactive-library-v0.5.0.zip';new=REPO/'releases/roadrunner-interactive-library-v0.6.0.zip'
if old.exists():
 with zipfile.ZipFile(old) as z:names=[r['path'] for r in json.loads(z.read('MANIFEST.json'))['files']]
 save(BASE/'release-inputs.json',names)
else:names=read(BASE/'release-inputs.json')
shutil.copy2(BASE/'release-inputs.json',DEST/'release-inputs.json');files={rel:REPO/rel for rel in names if (REPO/rel).exists()}
source=LAB/'12-Interactive-Motion-Plan/data/Quaternius-AnimationLibrary.glb'
if source.exists():files['sources/Quaternius-AnimationLibrary.glb']=source
for folder in [DEST,REPO/'controller',REPO/'assets/terrain',KIT/'skill/wheeled-motion-retarget']:
 for p in folder.rglob('*'):
  if p.is_file() and p.name!='release.json' and '__pycache__' not in p.parts:files[str(p.relative_to(REPO)).replace('\\','/')]=p
for name in ['interactive.html','interactive.css']:files[name]=REPO/name
manifest=[]
with zipfile.ZipFile(new,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as z:
 for rel,p in sorted(files.items()):
  b=p.read_bytes()
  if rel=='interactive.html':b=b.replace(b'href="./index.html"',b'href="https://wangyueban1503-art.github.io/roadrunner-motion-demo/"')
  z.writestr(rel,b);manifest.append({'path':rel,'bytes':len(b),'sha256':hashlib.sha256(b).hexdigest()})
 z.writestr('README.md',(BASE/'README.md').read_bytes());z.writestr('index.html','<!doctype html><meta http-equiv="refresh" content="0;url=interactive.html">');z.writestr('serve.py',(LAB/'13-Interactive-Controller/serve.py').read_bytes());z.writestr('requirements.txt','numpy==1.26.4\nscipy==1.13.1\nmujoco==3.8.0\n');z.writestr('MANIFEST.json',json.dumps({'version':'0.6.0','files':manifest,'excluded':'Caches, raw archive duplicates and Unity build cache; unchanged Unity reference project remains a separate v0.5 ZIP.'},indent=2))
release=read(REPO/'controller/release.json');release.update(version='0.6.0',zip=new.name,bytes=new.stat().st_size,sha256=sha(new));save(REPO/'controller/release.json',release)
save(KIT/'manifest.json',{'version':'0.6.0','files':[{'path':str(p.relative_to(KIT)).replace('\\','/'),'sha256':sha(p),'bytes':p.stat().st_size} for p in sorted(KIT.rglob('*')) if p.is_file() and p.name!='manifest.json' and '__pycache__' not in p.parts],'runtime':'../controller/ is authoritative; free terrain traversal in 16; v0.5 Unity fixed reference scenes retained separately.'})
print('Built v0.6 library:',new.stat().st_size,'bytes;',len(manifest),'hashed entries',flush=True)
