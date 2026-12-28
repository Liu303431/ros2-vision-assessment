from pathlib import Path
import sys
import csv
import numpy as np
import cv2
import json

here = Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent/'scripts'))
from detector import Detector, NAMES, annotate

out = here.parents[3]/'outputs'


def iou(a,b):
    x,y,x2,y2 = a
    u,v,u2,v2 = b
    inter = max(0,min(x2,u2)-max(x,u))*max(0,min(y2,v2)-max(y,v))
    return inter/((x2-x)*(y2-y)+(u2-u)*(v2-v)-inter)


def evaluate():
    model = Detector(here.parent/'model/cargo.npz')
    stats = np.zeros((4,3),int)
    examples = {}
    with (out/'predictions.csv').open('w') as f:
        log = csv.writer(f)
        log.writerow(['frame','class','score','x1','y1','x2','y2','iou','matched'])
        for path in sorted((out/'data/val').glob('*.jpg')):
            truth = []
            for row in path.with_suffix('.txt').read_text().splitlines():
                idx,cx,cy,w,h = map(float,row.split())
                truth.append((int(idx),((cx-w/2)*640,(cy-h/2)*360,(cx+w/2)*640,(cy+h/2)*360)))
                stats[int(idx),0] += 1
            frame = cv2.imread(str(path))
            preds = model.predict(frame)
            for category,score,box in preds:
                stats[category,1] += 1
                val,j = max([(iou(box,b),j) for j,(label,b) in enumerate(truth)
                             if label==category],default=(0,-1))
                log.writerow([path.name,NAMES[category],score,*box,val,int(val>=.5)])
                if val>=.5:
                    truth.pop(j)
                    stats[category,2]+=1
                    if category not in examples and val>.8 and score>.95 and len(preds)==1 and box[2]-box[0]>160:
                        examples[category] = annotate(frame,preds)
    metrics = {}
    for label,(gt,pred,hit) in zip(NAMES+('total',),np.vstack((stats,stats.sum(0))).tolist()):
        metrics[label] = dict(gt=gt,predicted=pred,tp=hit,precision=hit/max(pred,1),recall=hit/max(gt,1))
    print(metrics)
    (out/'metrics.json').write_text(json.dumps(metrics,indent=2))
    if len(examples)==4:
        cv2.imwrite(str(out/'validation.jpg'),np.vstack([np.hstack([examples[i],examples[i+1]]) for i in [0,2]]))


if __name__ == '__main__':
    evaluate()
