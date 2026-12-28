"""Render the supplied SDF at varied camera poses and project box corners for labels."""
from pathlib import Path
import itertools
import json
import subprocess
import xml.etree.ElementTree as ET
import cv2
import numpy as np

here = Path(__file__).resolve().parent
ws = here.parents[2]
out = ws.parent / 'outputs'
data = out / 'data'
config = json.loads((here/'config.json').read_text())
sdf = out / 'world/training_room.sdf'
rng = np.random.default_rng(config['seed'])
corners = np.array(list(itertools.product([-.1,.1],repeat=3)))
objects = []
for model in ET.parse(sdf).findall('world/model'):
    if model.get('name').startswith('cargo_'):
        label = Path(model.find('.//albedo_map').text).stem
        pos = np.fromstring(model.find('pose').text, sep=' ')[:3]
        objects.append((pos, config['names'].index(label)))


def labels(x,y,yaw):
    ca, sa = np.cos(yaw), np.sin(yaw)
    pitch = .75
    cp, sp = np.cos(pitch), np.sin(pitch)
    focal = 320 / np.tan(.6)
    for center, category in objects:
        dx, dy, dz = (corners + center - [x, y, .53]).T
        forward = ca*dx + sa*dy
        depth = cp*forward - sp*dz
        if depth.min() < .2:
            continue
        u = 320 + focal*(sa*dx - ca*dy)/depth
        v = 180 - focal*(sp*forward + cp*dz)/depth
        left, right = max(0,u.min()), min(640,u.max())
        top, bottom = max(0,v.min()), min(360,v.max())
        if right-left < 40 or bottom-top < 54:
            continue
        yield (category, (left+right)/1280, (top+bottom)/720,
               (right-left)/640, (bottom-top)/360)


def collect(split):
    dest = data/split
    dest.mkdir(exist_ok=True, parents=True)
    poses = data/(split+'.txt')
    with poses.open('w') as f:
        for i in range(config[split]):
            center, _ = objects[i%4]
            yaw = rng.uniform(-.65,.65)
            distance = rng.uniform(.175,.93)
            lateral = rng.uniform(-.48,.48)*distance
            x = center[0] - np.cos(yaw)*distance + np.sin(yaw)*lateral
            y = center[1] - np.sin(yaw)*distance - np.cos(yaw)*lateral
            name = f'{i:04d}'
            print(name,x,y,yaw,file=f)
            with (dest/(name+'.txt')).open('w') as ann:
                for box in labels(x,y,yaw):
                    print(*box,file=ann)
    subprocess.run([ws/'install/training_local/lib/training_local/render', sdf,
                    ws/'src/training_sim/assets/labels', poses, dest],check=True)
    for path in sorted(dest.glob('*.ppm')):
        if not cv2.imwrite(str(path.with_suffix('.jpg')), cv2.imread(str(path))):
            raise IOError(path)
        path.unlink()
    print(split,config[split],flush=True)


if __name__ == '__main__':
    collect('train')
    collect('val')
