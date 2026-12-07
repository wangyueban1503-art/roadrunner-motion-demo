"""Build a portable, explicit allow-list bundle; excludes caches, accounts and logs."""
from pathlib import Path
import shutil,json,hashlib,zipfile,xml.etree.ElementTree as ET
LAB=Path(__file__).resolve().parent;REPO=LAB/'05-GitHub-Deploy';KIT=REPO/'toolkit'
def copy(source,relative=None):
    source=Path(source);dest=KIT/(relative or source.relative_to(LAB))
    dest.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(source,dest)
def folder(source,pattern='*'):
    for f in (LAB/source).glob(pattern):
        if f.is_file():copy(f)
KIT.mkdir(parents=True,exist_ok=True)
folder('03-MuJoCo/meshes','*.stl');folder('03-MuJoCo','*.xml');copy(LAB/'02-Blender/Roadrunner-IROS.blend')
for section in ['scripts','model','inputs','outputs']:
    for f in (LAB/'07-Retarget-Pipeline'/section).glob('*'):
        if f.is_file() and f.suffix in ['.py','.mjs','.xml','.json','.npz']:copy(f)
for f in (LAB/'08-Physics-Motions').glob('*.py'):
    if f.name!='prepare_unity.py':copy(f)
unity_draft=KIT/'08-Physics-Motions/prepare_unity.py'
if unity_draft.exists():unity_draft.unlink()
copy(LAB/'08-Physics-Motions/extract-complex.mjs');copy(LAB/'08-Physics-Motions/Roadrunner-Physics.xml')
for section in ['sources','outputs']:
    for f in (LAB/'08-Physics-Motions'/section).glob('*'):
        if f.is_file() and f.suffix in ['.json','.amc','.bvh','.npz','.blend']:copy(f)
web=LAB/'04-Web-Demo/dist'
for f in web.glob('*'):
    if f.suffix in ['.html','.js','.css'] and f.name not in ['updates.html','updates.js','updates.css']:copy(f)
for subtree in ['vendor','assets/motions/hdm05','assets/motions/processed','assets/motions/complex']:
    for f in (web/subtree).rglob('*'):
        if f.is_file():copy(f)
copy(web/'assets/Roadrunner-IROS.glb')
copy(web/'assets/motions/catalog.json')
skill=LAB/'skill/wheeled-motion-retarget'
if not skill.exists():skill=Path.home()/'.codex/skills/wheeled-motion-retarget'
for f in skill.rglob('*'):
    if f.is_file() and f.suffix in ['.md','.yaml']:copy(f,Path('skill/wheeled-motion-retarget')/f.relative_to(skill))
for path in list((KIT/'03-MuJoCo').glob('*.xml'))+list((KIT/'07-Retarget-Pipeline/model').glob('*.xml'))+list((KIT/'08-Physics-Motions').glob('*.xml')):
    tree=ET.parse(path);compiler=tree.getroot().find('compiler')
    if compiler is not None:
        depth=path.parent.relative_to(KIT).parts
        compiler.set('meshdir',('/'.join(['..']*len(depth)))+'/03-MuJoCo/meshes')
        tree.write(path,encoding='utf8',xml_declaration=True)
(KIT/'requirements.txt').write_text('numpy==1.26.4\nscipy==1.13.1\nmujoco==3.8.0\nosqp==1.1.3\n',encoding='utf8')
runner='''from pathlib import Path
import sys,subprocess
ROOT=Path(__file__).resolve().parent
command=sys.argv[1] if len(sys.argv)>1 else 'help'
args=sys.argv[2:]
scripts={'simulate':'08-Physics-Motions/simulate.py','fit-complex':'08-Physics-Motions/fit_complex.py','fit':'07-Retarget-Pipeline/scripts/optimize_motion.py','validate':'07-Retarget-Pipeline/scripts/validate_pipeline.py','view':'08-Physics-Motions/view_mujoco.py','export-web':'08-Physics-Motions/export_web.py'}
if command=='serve':subprocess.run([sys.executable,'-m','http.server','8765','--directory',str(ROOT/'04-Web-Demo/dist')],check=True)
elif command in scripts:subprocess.run([sys.executable,str(ROOT/scripts[command]),*args],check=True)
else:print('Commands: serve, fit, fit-complex, simulate, validate, view, export-web. Example: python run.py simulate crouch --controller lqr')
'''
(KIT/'run.py').write_text(runner,encoding='utf8')
copy(LAB/('TOOLKIT-README.md' if (LAB/'TOOLKIT-README.md').exists() else 'README.md'),'README.md')
copy(LAB/'build_toolkit.py','build_toolkit.py')
manifest=[]
for f in sorted(KIT.rglob('*')):
    if f.is_file() and f.name!='manifest.json' and '__pycache__' not in f.parts:manifest.append({'path':str(f.relative_to(KIT)).replace('\\','/'),'bytes':f.stat().st_size,'sha256':hashlib.sha256(f.read_bytes()).hexdigest()})
(KIT/'manifest.json').write_text(json.dumps({'version':'0.2','files':manifest,'excluded':'Unity scenes deferred; no application installers, venv, credentials, caches or logs included'},indent=2),encoding='utf8')
release=REPO/'releases';release.mkdir(exist_ok=True)
zip_path=release/'roadrunner-motion-toolkit-v0.2.zip'
with zipfile.ZipFile(zip_path,'w',zipfile.ZIP_DEFLATED,compresslevel=6) as archive:
    for f in KIT.rglob('*'):
        if f.is_file() and '__pycache__' not in f.parts:archive.write(f,'toolkit/'+str(f.relative_to(KIT)).replace('\\','/'))
print('Toolkit:',len(manifest),'files;',round(zip_path.stat().st_size/1024/1024,2),'MB ZIP')
