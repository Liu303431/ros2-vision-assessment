"""Post-run checks. Only this evaluator reads the Gazebo poses."""
import csv
import json
import math
import sys
from pathlib import Path

run = Path(sys.argv[1])
mode = sys.argv[2]


def read(name):
    with (run/name).open() as f:
        return list(csv.DictReader(f))


poses = read('truth.csv')
results = {'mode':mode,'duration_s':float(poses[-1]['time'])}
if mode=='keyboard':
    drive = read('drive.csv')
    silent = [row for row in drive if row['key']=='silence']
    assert float(silent[-1]['v_cmd'])>.1
    assert max(abs(float(silent[-1][k])) for k in ('fl','rl','fr','rr'))<.03
    results['silent_wheel_stop_s'] = float(next(row['time'] for row in silent
        if abs(float(row['fl']))<.03))-float(silent[0]['time'])
    results['forward_m'] = max(float(p['x']) for p in poses)-float(poses[0]['x'])
    results['max_yaw_rad'] = max(abs(float(p['yaw'])) for p in poses)
    assert results['forward_m']>.15 and results['max_yaw_rad']>.25
else:
    task = (run/'task.log').read_text()
    assert 'Lift finished with seal active' in task
    results['lift_m'] = float(poses[-1]['tool_z'])-float(poses[50]['tool_z'])
    assert results['lift_m']>.07
    if mode=='vision':
        rows = read('servo.csv')
        assert int(rows[-1]['stable'])>=6
        t = float(rows[-1]['time'])
        pose = min(poses,key=lambda row:abs(float(row['time'])-t))
        dx = float(pose['tool_x'])-float(pose['x'])
        dy = float(pose['tool_y'])-float(pose['y'])
        a = float(pose['yaw'])
        x,y = dx*math.cos(a)+dy*math.sin(a),dy*math.cos(a)-dx*math.sin(a)
        results.update(stop_s=t,detected_x=float(rows[-1]['x']),detected_y=float(rows[-1]['y']),
                       measured_x=x,measured_y=y,offset_m=math.hypot(x-.445,y))
        assert results['offset_m']<.04
print(json.dumps(results,indent=2))
(run/'result.json').write_text(json.dumps(results,indent=2)+'\n')
