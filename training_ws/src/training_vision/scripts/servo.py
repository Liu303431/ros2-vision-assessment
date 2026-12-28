"""Geometry and proportional control in base_footprint (metres, radians)."""
import math
import cv2
import numpy as np


def locate(depth, box, intrinsics, rotation, translation):
    """Fit the known 20 cm square to depth samples from the top surface."""
    left, top, right, bottom = box
    h,w = depth.shape
    v,u = np.mgrid[max(0,top-28):min(h,bottom+28):2,max(0,left-28):min(w,right+28):2]
    d = depth[v,u]
    valid = np.isfinite(d) & (d>.2) & (d<2)
    if valid.sum()<60:
        return None
    d,u,v = d[valid],u[valid],v[valid]
    fx,fy,cx,cy = intrinsics
    optical = np.column_stack(((u-cx)*d/fx,(v-cy)*d/fy,d))
    points = optical@rotation.T+translation
    surface = points[(np.abs(points[:,2]-.20)<.006),:2].astype('f')
    if len(surface)<85 or (top < 3 and np.ptp(surface[:,0])<.13):
        # At the top edge of the image only the vertical face may be visible.
        face = points[(points[:,2]>.025)&(points[:,2]<.19),:2]
        if len(face)<120:
            return None
        center = np.median(face,axis=0)
        if center[0]<.7:
            return None
        return center+[.1,0]
    rect = cv2.minAreaRect(surface)
    if min(rect[1])<.04 or max(rect[1])>.26:
        return None
    angle = math.radians(rect[2])
    axes = np.array([[math.cos(angle),-math.sin(angle)],[math.sin(angle),math.cos(angle)]])
    projected = surface@axes
    lo,hi = np.percentile(projected,[.5,99.5],axis=0)
    mid = (lo+hi)*.5
    # Near the camera the front edge can extend below row 359. Recover it
    # from the opposite visible edge rather than taking a biased median.
    if bottom>=340:
        viewpoint = translation[:2]@axes
        mid = np.where(viewpoint<mid,hi-.10,lo+.10)
    return axes@mid


def command(x,y):
    angle = math.atan2(y,x)
    error = x-.445
    done = abs(error)<.014 and abs(y)<.014
    if done:
        return 0.,0.,True
    turn = np.clip(2.65*angle,-.95,.95)
    speed = np.clip(.86*error,-.065,.235) if abs(angle)<.16 else 0.
    return float(speed),float(turn),False
