"""Fit shared convolution kernels, objectness, box offsets and class scores with Adam."""
import ctypes
import csv
import json
from pathlib import Path
import sys
import cv2
import numpy as np

here = Path(__file__).resolve().parent
sys.path.insert(0,str(here.parent/'scripts'))
from detector import forward, grids, scores
from darknet import export

out = here.parents[3]/'outputs'
model = here.parent/'model/cargo.npz'
cfg = json.loads((here/'config.json').read_text())
rng = np.random.default_rng(cfg['seed'])
multiply = np.matmul
if (out/'gemm.so').exists():
    product = ctypes.CDLL(str(out/'gemm.so')).product
    product.restype = None
    product.argtypes = [np.ctypeslib.ndpointer(dtype=np.float32,flags='C_CONTIGUOUS')]*3+[ctypes.c_int]*3
    def multiply(a,b):
        assert a.shape[1]==b.shape[0]
        c = np.empty((len(a),b.shape[1]),dtype='f')
        product(np.ascontiguousarray(a),np.ascontiguousarray(b),c,len(a),b.shape[1],a.shape[1])
        return c


def dataset(split):
    features,targets = [],[]
    for path in sorted((out/'data'/split).glob('*.jpg')):
        frame = cv2.imread(str(path))
        boxes = np.array([list(map(float,row.split())) for row in
                          path.with_suffix('.txt').read_text().splitlines()]).reshape(-1,5)
        for windows,centers,scale in grids(frame,cfg):
            targets_grid = np.zeros((len(centers),6),dtype='f')
            close = np.zeros(len(centers),dtype=bool)
            for label,cx,cy,width,height in boxes:
                shift = [cx*640,cy*360]*scale/cfg['stride']-centers
                wh = [width*640,height*360]*scale/cfg['anchor']
                distance = np.abs(shift).max(1)
                close |= distance<1.65
                if .73 <= np.sqrt(wh.prod()) < 1.45:
                    hit = distance<.56
                    targets_grid[hit,0] = 1
                    targets_grid[hit,1:3] = shift[hit]
                    targets_grid[hit,3:5] = np.log(wh)
                    targets_grid[hit,5] = label
            # Retain hard negatives close to cargo and sample the rest.
            chosen = (targets_grid[:,0]>0) | (rng.random(len(centers)) < np.where(close,.42,.008))
            features.append(windows[chosen])
            targets.append(targets_grid[chosen])
    x,y = np.vstack(features),np.vstack(targets)
    print(split,len(x),'positive cells',int(y[:,0].sum()),flush=True)
    return x,y


def objective(raw,y):
    obj,prob = scores(raw)
    pos = y[:,0]>0
    n = max(1,pos.sum())
    weights = np.where(pos,1.,.24)
    loss_obj = (weights*(np.logaddexp(0,raw[:,0])-raw[:,0]*y[:,0])).sum()/n
    xy = 1/(1+np.exp(-np.clip(raw[pos,1:3],-30,30)))
    delta = raw[pos,1:5]-y[pos,1:5]
    delta[:,:2] = xy-.5-y[pos,1:3]
    label = y[pos,5].astype(int)
    cls = prob[pos]
    loss_class = -np.log(cls[np.arange(len(label)),label]+1e-8).sum()/n
    grad = np.zeros_like(raw)
    grad[:,0] = weights*(obj-y[:,0])
    grad[pos,1:5] = 5*delta
    cls[np.arange(len(label)),label] -= 1
    grad[pos,1:3] *= xy*(1-xy)
    grad[pos,5:] = cls
    return loss_obj+loss_class+2.5*(delta**2).sum()/n,grad/n


def train():
    x,y = dataset('train')
    vx,vy = dataset('val')
    vx = (vx.astype('f')-128)/128
    params = []
    dim = x.shape[1]
    for width in cfg['hidden']+[9]:
        params.extend([rng.normal(0,np.sqrt(2/dim),(dim,width)).astype('f'), np.zeros(width,'f')])
        dim = width
    first,second = [[np.zeros_like(p) for p in params] for _ in range(2)]
    step,best = 0,float('inf')
    with (out/'training.csv').open('w') as log:
        writer = csv.writer(log)
        writer.writerow(['epoch','lr','loss','val_loss','positive_class_acc'])
        for epoch in range(cfg['epochs']):
            lr = cfg['lr']*(.1+.9*np.cos(np.pi*epoch/2/cfg['epochs'])**2)
            order = rng.permutation(len(y))
            losses = []
            for start in range(0,len(order),cfg['batch']):
                ix = order[start:start+cfg['batch']]
                batch = x[ix].astype('f')
                gain = rng.uniform(.8,1.18,(len(ix),1)).astype('f')
                batch = (np.clip(batch*gain,0,255)-128)/128
                a,b,raw = forward(batch,params,multiply)
                loss,d = objective(raw,y[ix])
                losses.append(loss)
                db = multiply(d,params[4].T)*(b>0)
                da = multiply(db,params[2].T)*(a>0)
                gradients = [multiply(batch.T,da),da.sum(0),multiply(a.T,db),db.sum(0),
                             multiply(b.T,d),d.sum(0)]
                step += 1
                for p,g,m,v in zip(params,gradients,first,second):
                    m[:] = .9*m+.1*g
                    v[:] = .999*v+.001*g*g
                    p -= lr*(m/(1-.9**step))/(np.sqrt(v/(1-.999**step))+1e-8)
            raw = forward(vx,params,multiply)[2]
            val = objective(raw,vy)[0]
            pos = vy[:,0]>0
            accuracy = np.mean(raw[pos,5:].argmax(1)==vy[pos,5])
            row = [epoch+1,lr,np.mean(losses),val,accuracy]
            writer.writerow(row)
            log.flush()
            print(*row,flush=True)
            if val < best:
                best = val
                export(model.parent,cfg,params)
                np.savez(model,**dict(zip(['w1','b1','w2','b2','w3','b3'],params)),**cfg)


if __name__ == '__main__':
    train()
