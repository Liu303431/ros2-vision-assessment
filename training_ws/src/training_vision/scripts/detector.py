"""Train with im2col, deploy a single-anchor YOLOv2 Region head with OpenCV DNN."""
from pathlib import Path
import cv2
import numpy as np

NAMES = ('food', 'tool', 'instrument', 'medicine')


def grids(frame, cfg):
    height, width = frame.shape[:2]
    stride, kernel = cfg['stride'], cfg['kernel']
    pad = (kernel-stride)//2
    for w in cfg['scales']:
        h = int(round(w*height/width))
        small = cv2.resize(frame,(w,h),interpolation=cv2.INTER_AREA)
        # Pad partial edge cells with the same value as the zero-centered input.
        padded = np.pad(small, ((pad,pad+(-h)%stride),(pad,pad),(0,0)),
                        constant_values=128)
        windows = np.lib.stride_tricks.sliding_window_view(padded,(kernel,kernel),axis=(0,1))
        windows = windows[::stride,::stride].transpose(0,1,3,4,2)
        rows, cols = windows.shape[:2]
        y,x = np.indices((rows,cols))
        centers = np.column_stack((x.ravel(),y.ravel()))+.5
        yield windows.reshape(rows*cols,-1), centers, np.array([w/width,h/height])


def forward(x, params, product=np.matmul):
    w1,b1,w2,b2,w3,b3 = params
    a = np.maximum(0, product(x,w1)+b1)
    b = np.maximum(0, product(a,w2)+b2)
    return a, b, product(b,w3)+b3


def scores(raw):
    obj = 1/(1+np.exp(-np.clip(raw[:,0],-40,40)))
    logits = raw[:,5:]
    prob = np.exp(logits-logits.max(1,keepdims=True))
    return obj, prob/prob.sum(1,keepdims=True)


class Detector:
    def __init__(self, weights):
        with np.load(weights,allow_pickle=False) as model:
            self.config = {k:model[k].tolist() for k in ('kernel','stride','scales','anchor')}
            if tuple(model['names']) != NAMES:
                raise ValueError('Unexpected class order')

        stem = Path(weights)
        self.net = cv2.dnn.readNetFromDarknet(str(stem.with_suffix('.cfg')),
                                              str(stem.with_suffix('.weights')))
        cv2.setNumThreads(2)

    def predict(self, frame, threshold=.95):
        height,width = frame.shape[:2]
        outputs = []
        stride = self.config['stride']
        for w in self.config['scales']:
            h = round(w*height/width)
            small = cv2.resize(frame,(w,h),interpolation=cv2.INTER_AREA)
            # Complete the bottom grid cell, then undo padding when decoding.
            padded = cv2.copyMakeBorder(small,0,(-h)%stride,0,0,
                                        cv2.BORDER_CONSTANT,value=(128,128,128))
            blob = cv2.dnn.blobFromImage(padded,1/128,mean=(128,128,128))
            self.net.setInput(blob)
            predictions = self.net.forward()
            predictions[:,:4] *= [width,height*len(padded)/h]*2
            outputs.append(predictions)
        raw = np.vstack(outputs)
        ids = raw[:,5:].argmax(1)
        confidence = raw[:,5:].max(1)
        boxes = raw[:,:4].copy()
        boxes[:,:2] -= boxes[:,2:4]/2
        keep = cv2.dnn.NMSBoxes(boxes.tolist(),confidence.tolist(),threshold,.35)
        result = []
        for i in np.asarray(keep,dtype=int).ravel():
            left,top,w,h = boxes[i]
            x1,y1 = max(0,round(left)),max(0,round(top))
            x2,y2 = min(frame.shape[1],round(left+w)),min(frame.shape[0],round(top+h))
            if x2>x1 and y2>y1:
                result.append((int(ids[i]),float(confidence[i]),(x1,y1,x2,y2)))
        return result


def annotate(frame, predictions):
    result = frame.copy()
    for idx,score,(left,top,right,bottom) in predictions:
        color = [(30,165,50),(170,65,130),(200,70,20),(50,55,195)][idx]
        cv2.rectangle(result,(left,top),(right,bottom),color,2)
        y = max(top,26)
        text = f'{NAMES[idx]} {score:.2f}'
        width = cv2.getTextSize(text,cv2.FONT_HERSHEY_SIMPLEX,.6,2)[0][0]
        cv2.rectangle(result,(left,y-26),(left+width+10,y),color,-1)
        cv2.putText(result,text,(left+4,y-6),cv2.FONT_HERSHEY_SIMPLEX,.6,(255,255,255),2,cv2.LINE_AA)
    return result
