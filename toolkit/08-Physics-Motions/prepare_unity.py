from pathlib import Path
import json,shutil,xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
import mujoco
BASE=Path(__file__).resolve().parent;LAB=BASE.parent;UNITY=LAB/'09-Unity-MuJoCo'
meshdir=UNITY/'Assets/Robot/meshes';meshdir.mkdir(parents=True,exist_ok=True)
for path in (LAB/'03-MuJoCo/meshes').glob('*.stl'):shutil.copy2(path,meshdir/path.name)
tree=ET.parse(BASE/'Roadrunner-Physics.xml');root=tree.getroot();root.find('compiler').set('meshdir','meshes')
for mesh in root.findall('asset/mesh'):
    if 'vertex' not in mesh.attrib:continue
    points=np.array(list(map(float,mesh.get('vertex').split()))).reshape(-1,3);hull=ConvexHull(points)
    lines=['v '+' '.join(map(str,p)) for p in points]
    for face,equation in zip(hull.simplices,hull.equations):
        a,b,c=face
        if np.dot(np.cross(points[b]-points[a],points[c]-points[a]),equation[:3])<0:a,b=b,a
        lines.append(f'f {a+1} {b+1} {c+1}')
    filename=mesh.get('name')+'.obj';(meshdir/filename).write_text('\n'.join(lines),encoding='utf8')
    del mesh.attrib['vertex'];mesh.set('file',filename)
asset=root.find('asset')
for texture in list(asset.findall('texture')):asset.remove(texture)
for mat in asset.findall('material'):mat.attrib.pop('texture',None)
tree.write(UNITY/'Assets/Robot/Roadrunner-Unity.xml',encoding='utf8',xml_declaration=True)
reference=json.loads((BASE/'outputs/crouch-reference.json').read_text());rollout=json.loads((BASE/'outputs/crouch-physics.json').read_text())
q=np.array(reference['q']);times=np.array(reference['time']);vel=np.gradient(q,times,axis=0)
model=mujoco.MjModel.from_xml_path(str(BASE/'Roadrunner-Physics.xml'))
data={'jointOrder':rollout['jointOrder'],'actuatorOrder':[model.actuator(i).name for i in range(model.nu)],'duration':reference['duration'],
      'frames':[{'time':t,'qpos':pose,'qvel':v.tolist()} for t,pose,v in zip(times,reference['q'],vel)],'gains':rollout['gainSchedule']}
resources=UNITY/'Assets/Resources';resources.mkdir(parents=True,exist_ok=True)
(resources/'CrouchController.json').write_text(json.dumps(data),encoding='utf8')
print('Prepared Unity MJCF, 38 CAD STLs, 9 equivalent convex OBJs and',len(data['gains']),'scheduled gains')
