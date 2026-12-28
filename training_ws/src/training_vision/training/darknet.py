"""Serialize a single-anchor YOLOv2 head and convolution weights for OpenCV DNN."""
import numpy as np


def export(folder,cfg,params):
    kernel = cfg['kernel']
    stride = cfg['stride']
    anchor = cfg['anchor']/stride
    layers = ['[net]','width=104','height=60','channels=3']
    with (folder/'cargo.weights').open('wb') as f:
        np.array([0,2,0,0,0],dtype='<i4').tofile(f)
        for i in range(3):
            weights,bias = params[2*i:2*i+2]
            if i==0:
                # Convert HWC im2col to Darknet's output x channel x y x x.
                filters = weights.T.reshape(-1,kernel,kernel,3).transpose(0,3,1,2)
            elif i==1:
                filters = weights.T
            else:
                # Darknet stores x,y,w,h before objectness.
                order = [1,2,3,4,0,5,6,7,8]
                filters,bias = weights.T[order],bias[order]
            np.asarray(bias,dtype='<f4').tofile(f)
            np.ascontiguousarray(filters,dtype='<f4').tofile(f)
            layers.extend(['','[convolutional]',f'filters={len(bias)}',
                           f'size={kernel if i==0 else 1}',f'stride={stride if i==0 else 1}',
                           f'padding={(kernel-stride)//2 if i==0 else 0}',
                           'activation=linear' if i==2 else 'activation=relu'])
    layers.extend(['','[region]',f'anchors={anchor}, {anchor}','classes=4','coords=4',
                   'num=1','softmax=1','nms_threshold=0'])
    (folder/'cargo.cfg').write_text('\n'.join(layers)+'\n')
