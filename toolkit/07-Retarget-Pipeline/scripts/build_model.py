from pathlib import Path
import json
import numpy as np
import xml.etree.ElementTree as ET
from scipy.spatial import ConvexHull
import struct

BASE = Path(__file__).resolve().parents[2]
OUT = BASE / '07-Retarget-Pipeline/model'
OUT.mkdir(exist_ok=True, parents=True)
tree = ET.parse(BASE / '03-MuJoCo/Roadrunner-Ground.xml')
root = tree.getroot()
root.set('model', 'Roadrunner shared geometry - assumed mechanical limits')
root.find('compiler').set('meshdir', str(BASE / '03-MuJoCo/meshes'))
torso = root.find('worldbody/body')
torso.set('pos', '0 0 0')
for side in ['L', 'R']:
    carrier = torso.find(f"body[@name='{side}_02_Hip_carrier']")
    carrier.insert(1, ET.Element('joint', name=side+'_Hip_yaw_demo', type='hinge', axis='0 0 1', range='-120 120', damping='.05', armature='.0002'))
    carrier.find(f"joint[@name='{side}_Hip_roll']").set('axis', '0 -1 0')
    root.find('actuator').append(ET.Element('position', name=side+'_Hip_yaw_demo', joint=side+'_Hip_yaw_demo', kp='18', kv='.65', ctrlrange='-2.0943951024 2.0943951024', forcerange='-4 4'))

# CAD parts are represented by conservative convex envelopes. They are not factory collision models.
part_bodies = [torso] + [b for b in torso.iter('body') if b is not torso]
groups = {}
for body in part_bodies:
    visuals = [g for g in body.findall('geom') if g.get('name','').startswith('visual_')]
    if not visuals:
        continue
    part = int(visuals[0].get('name').split('_')[1])
    vertices = []
    for geom in visuals:
        mesh = root.find(f"asset/mesh[@name='{geom.get('mesh')}']")
        data = (BASE/'03-MuJoCo/meshes'/mesh.get('file')).read_bytes()
        count = struct.unpack_from('<I', data, 80)[0]
        records = np.frombuffer(data, dtype=np.dtype([('n','<f4',(3,)),('v','<f4',(3,3)),('a','<u2')]), offset=84, count=count)
        vertices.extend(records['v'].reshape(-1,3))
    vertices = np.unique(np.round(vertices,7), axis=0)
    if part in [2,6]:
        # The first 35 mm contain the intended hip bearing/shaft assembly.
        # Keep the distal upper-leg envelope separate from that assembly overlap.
        vertices = vertices[np.linalg.norm(vertices,axis=1) > .035]
    hull = ConvexHull(vertices)
    # Inline vertices avoid changes to the original meshes.
    name = f'collision_hull_{part:02d}'
    root.find('asset').append(ET.Element('mesh', name=name, vertex=' '.join(f'{v:.8g}' for v in vertices[hull.vertices].ravel())))
    body.append(ET.Element('geom', name=f'hull_{part:02d}', type='mesh', mesh=name, density='0', group='3', rgba='.2 .6 .9 .15', contype='0' if part in [4,8] else '2', conaffinity='0' if part in [4,8] else '3'))
    groups[part] = {'body':body.get('name'),'geoms':[g.get('name') for g in visuals]}

# Only assembly-neighbour pairs are excluded; explicit audits also test torso vs upper legs.
pairs = []
for left in [1,2,3,4]:
    for right in [5,6,7,8]:
        pairs.append([left,right])
pairs += [[0,p] for p in [2,3,4,6,7,8]] + [[2,4],[6,8]]
profile = {
    'schema':'roadrunner-shared-model/1', 'model':'Roadrunner-Shared.xml',
    'units':'meters,radians,seconds', 'world':'MuJoCo Z-up; web maps [x,y,z] to [x,z,-y]',
    'assumptions':['Hip yaw and all mechanical limits are provisional demonstration parameters.','CAD geometry is a visual reconstruction, not factory CAD.','Mass and inertia are prior demonstration assumptions, not identified physical parameters.'],
    'jointOrder':['base_x','base_y','base_z','base_yaw','base_pitch','base_bank','L_Hip_yaw_demo','L_Hip_roll','L_Hip_pitch','L_Knee_pitch','L_Wheel_spin','R_Hip_yaw_demo','R_Hip_roll','R_Hip_pitch','R_Knee_pitch','R_Wheel_spin'],
    'collisionPairs':pairs, 'parts':groups,
    'limits':{'jointSpeed':2.1,'jointAcceleration':8.0,'wheelSpeed':10.0,'safetyClearance':.0015},
    'excludedAssemblyNeighbours':[[0,1],[0,5],[1,2],[2,3],[3,4],[5,6],[6,7],[7,8]],
    'hipBearingExclusionRadius':.035,
}
for actuator in list(root.find('actuator')):
    if actuator.get('joint','').startswith('base_'):
        root.find('actuator').remove(actuator)
tree.write(OUT/'Roadrunner-Shared.xml', encoding='utf-8', xml_declaration=True)
(OUT/'robot-profile.json').write_text(json.dumps(profile, ensure_ascii=False, indent=2), encoding='utf-8')
print('Built shared model with 9 conservative CAD hulls and', len(pairs), 'self-collision pairs')
