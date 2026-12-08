"""Extract measured stair gait rhythm; derived FK tasks are explicitly not raw markers."""
from pathlib import Path
import hashlib, io, json, zipfile
import numpy as np
from scipy.io import loadmat

BASE = Path(__file__).resolve().parent
URL = 'https://tudatalib.ulb.tu-darmstadt.de/items/808072bb-c1d7-4abf-b373-db654e8d06b4'
FILES = [
    ('Darmstadt-FullyProcessed.zip', '5549c791-717a-4733-8092-ecdc0532b641', '01c02de5adfd1878890185ba52e4bf36'),
    ('Darmstadt-Documentation.zip', '4d9cd942-8491-42a2-b2bc-eff17a106b0d', '4bbb4a2ce50c043f7fc40e66fa66018c'),
    ('Darmstadt-Example-Scripts.zip', '2f0b6996-4404-422d-a5d2-c1de0bcca9cd', 'a7e9f878229826c91a2159a5a137ae63'),
]
source = {
    'name': 'Darmstadt stair ambulation dataset', 'url': URL,
    'doi': '10.48328/tudatalib-1182', 'license': 'CC-BY-4.0',
    'licenseUrl': 'https://creativecommons.org/licenses/by/4.0/',
    'authors': ['Martin Grimmer', 'Guoping Zhao', 'Julian Zeiss', 'Florian Weigand', 'Sascha Lamm', 'Martin Steil', 'Adrian Heller'],
    'licenseEvidence': 'Institutional DSpace item metadata dc.rights.license=CC-BY-4.0, verified 2026-12-08.',
    'attribution': 'Grimmer et al. (2023), Darmstadt stair ambulation dataset, DOI 10.48328/tudatalib-1182. Task extraction and normalized two-link FK derived for this robot study; no endorsement implied.',
}
rows = []
for name, identifier, md5 in FILES:
    b = (BASE / name).read_bytes()
    assert hashlib.md5(b).hexdigest() == md5, name
    rows.append({'file': name, 'bytes': len(b), 'md5': md5, 'md5MatchesInstitution': True,
                 'sha256': hashlib.sha256(b).hexdigest(),
                 'downloadUrl': f'https://tudatalib.ulb.tu-darmstadt.de/server/api/core/bitstreams/{identifier}/content'})
manifest = {'source': source, 'files': rows, 'retrieved': '2026-12-08'}
(BASE / 'stair-source-manifest.json').write_bytes(json.dumps(manifest, indent=2).encode('utf8'))

with zipfile.ZipFile(BASE / FILES[0][0]) as archive:
    mat_bytes = archive.read('FullyProcessed/Data_fully_processed.mat')
data = loadmat(io.BytesIO(mat_bytes), simplify_cells=True)['data']
clips = []
for mode in ['ascent', 'descent']:
    raw = data['low'][mode]['stride6']
    curve = lambda key: np.asarray(raw[key]['grand_mean'], dtype=float)
    duration = float(curve('Duration_stride'))
    stance = float(curve('Duration_stance'))
    ratio = stance / duration
    ts = np.linspace(0, duration, int(np.ceil(duration * 120)) + 1)
    u = ts / duration
    grid = np.linspace(0, 1, 100)
    sample = lambda key, phase: np.interp(phase, grid, curve(key))
    com_y = sample('CoM_y', u)
    com_x = sample('CoM_x', u)
    # The public FullyProcessed subset does not contain pelvis/ankle XYZ.
    # Unit-total-length thigh/shank FK is a shape task derived from measured angles.
    legs = []
    for side in [0, 1]:
        offset = side * .5
        phase = (u + offset) % 1
        if side == 0: phase[-1] = 1
        thigh, shank = sample('Athi', phase), sample('Asha', phase)
        forward = -.5 * np.sin(thigh) - .5 * np.sin(shank)
        vertical = -.5 * np.cos(thigh) - .5 * np.cos(shank)
        contact = phase <= ratio
        # Remove the line joining toe-off to next touchdown to obtain a
        # terrain-independent swing-clearance shape. This is inferred, not measured force.
        z0 = -.5 * np.cos(sample('Athi', ratio)) - .5 * np.cos(sample('Asha', ratio))
        z1 = -.5 * np.cos(sample('Athi', 1.0)) - .5 * np.cos(sample('Asha', 1.0))
        blend = np.clip((phase-ratio)/(1-ratio), 0, 1)
        lift = np.where(contact, 0, np.maximum(0, vertical - (z0 + (z1-z0)*blend)))
        lift /= max(.001, float(lift.max()))
        legs.append({'side': 'left' if side == 0 else 'right', 'phase': phase.tolist(),
                     'footHipNormalized': np.column_stack([forward, vertical]).tolist(),
                     'swingLift01': lift.tolist(), 'contactIntent': contact.tolist(),
                     'hipRad': sample('Ahip', phase).tolist(), 'kneeRad': sample('Akne', phase).tolist(),
                     'ankleRad': sample('Aank', phase).tolist(),
                     'thighRad': thigh.tolist(), 'shankRad': shank.tolist()})
    item = {'id': 'stairs-'+mode, 'source': source, 'sourceFile': FILES[0][0],
            'sourceFileSha256': rows[0]['sha256'], 'sourceMatSha256': hashlib.sha256(mat_bytes).hexdigest(),
            'sourceKey': f'data.low.{mode}.stride6.*.grand_mean', 'duration': duration,
            'times': ts.tolist(), 'sourcePhase': u.tolist(),
            'rootHeightM': com_y.tolist(), 'rootHeightDeltaM': (com_y-com_y[0]).tolist(),
            'rootForwardM': com_x.tolist(), 'rootForwardDeltaM': (com_x-com_x[0]).tolist(),
            'stanceSeconds': stance, 'stanceFraction': ratio, 'legs': legs,
            'sourceStair': {'heightM': .1, 'depthM': .29, 'slopeDegrees': 19},
            'coordinate': {'sourceFullyProcessed': 'CoM_x=forward world coordinate, CoM_y=up, radian joint angles; descent world X decreases.',
                           'taskFoot': '[forward relative to hip, vertical relative to hip], dimensionless per unit total leg length; +forward along current travel.',
                           'angleConvention': 'Ahip positive flexion; Akne positive extension (flexion negative). Athi and Asha are measured absolute sagittal segment angles.'},
            'limitations': ['rootHeightM is measured center of mass height, a task proxy, NOT measured pelvis height.',
                            'Foot relative coordinates are inferred equal-length two-link FK from measured Athi/Asha, NOT measured marker positions.',
                            'Bilateral phases are a symmetric half-cycle construction from one grand-mean stride, NOT a reconstructed synchronized bilateral trial.',
                            'Contact intent uses measured mean stance/stride durations; per-sample bilateral contacts are inferred, NOT raw forceplate events.',
                            'Times reconstructed from mean stride duration; original 200Hz recordings were normalized to 100 gait-cycle samples.',
                            'Hip/knee/ankle channels are for source task analysis; do not copy into robot motor channels. Robot fitting must enforce its own axes, limits and rolling constraints.']}
    for leg in legs:
        assert np.isfinite(leg['footHipNormalized']).all()
        assert sum(leg['contactIntent']) > 0 and sum(leg['contactIntent']) < len(ts)
    clips.append(item)
output = {'schema': 'sourced-stair-tasks/1', 'source': source, 'clips': clips,
          'normalization': 'Unit leg FK and measured CoM/contact timing are independent task inputs; robot terrain/leg length sets actual step amplitude.',
          'validation': 'Source extraction only; no robot fit, physics or contact certificate.'}
(BASE/'stair-source-tasks.json').write_bytes(json.dumps(output, separators=(',', ':')).encode('utf8'))
print(json.dumps({'file':'stair-source-tasks.json', 'clips':[{'id':c['id'],'duration':c['duration'],'samples':len(c['times']),'stanceFraction':c['stanceFraction']} for c in clips]}))
