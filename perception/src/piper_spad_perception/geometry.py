"""Optical-frame RGB-D geometry; z-depth in metres, aligned rectified images only."""
import numpy as np

def mask_points(mask,depth,K,min_depth=.05,max_depth=2.,stride=1):
    mask=np.asarray(mask,dtype=bool);depth=np.asarray(depth,dtype=float);K=np.asarray(K,dtype=float)
    if mask.shape!=depth.shape or depth.ndim!=2 or K.shape!=(3,3):raise ValueError('Shape mismatch')
    if stride<1 or int(stride)!=stride:raise ValueError('Invalid stride')
    if not np.isfinite(K).all() or K[0,0]<=0 or K[1,1]<=0:raise ValueError('Invalid camera intrinsics')
    if not np.isfinite([min_depth,max_depth]).all() or not 0<min_depth<max_depth:raise ValueError('Invalid depth bounds')
    valid=mask & np.isfinite(depth) & (depth>=min_depth) & (depth<=max_depth)
    y,x=np.nonzero(valid);x=x[::stride];y=y[::stride];z=depth[y,x]
    return np.stack(((x-K[0,2])*z/K[0,0],(y-K[1,2])*z/K[1,1],z),axis=1)

def leaf_plane(points,min_points=30,max_residual_m=.003):
    points=np.asarray(points,dtype=float)
    if points.ndim!=2 or points.shape[1]!=3 or len(points)<min_points or not np.isfinite(points).all():
        raise ValueError('Insufficient/invalid leaf points')
    center=np.median(points,axis=0)
    distances=np.linalg.norm(points-center,axis=1)
    points=points[distances<=np.quantile(distances,.95)]
    center=points.mean(axis=0)
    _,s,vh=np.linalg.svd(points-center,full_matrices=False)
    if s[1]<1e-6:raise ValueError('Degenerate leaf geometry')
    normal=vh[-1]
    if normal@center>0:normal=-normal  # toward camera; not a choice of robot approach side
    residual=float(np.sqrt(np.mean(((points-center)@normal)**2)))
    if residual>max_residual_m:raise ValueError('Leaf patch too curved/noisy for local plane')
    return {'center_m':center.tolist(),'normal':normal.tolist(),'rms_residual_m':residual,'point_count':len(points)}

def transform_pose(position,rotation,T):
    position=np.asarray(position,float);rotation=np.asarray(rotation,float);T=np.asarray(T,float)
    if position.shape!=(3,) or rotation.shape!=(3,3) or T.shape!=(4,4):raise ValueError('Invalid transform shapes')
    if not all(np.isfinite(x).all() for x in (position,rotation,T)):raise ValueError('Nonfinite transform')
    for R in (rotation,T[:3,:3]):
        if not np.allclose(R.T@R,np.eye(3),atol=1e-6) or not np.isclose(np.linalg.det(R),1):raise ValueError('Invalid rotation')
    if not np.allclose(T[3],[0,0,0,1]):raise ValueError('Invalid homogeneous transform')
    return T[:3,:3]@position+T[:3,3],T[:3,:3]@rotation
