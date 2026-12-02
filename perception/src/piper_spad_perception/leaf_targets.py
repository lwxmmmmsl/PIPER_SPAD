"""RGB-D leaf candidates. Surface points are not calibrated SPAD insertion poses."""
import numpy as np
from .geometry import mask_points, leaf_plane, transform_pose


def project_normal_base_radial_orthogonal(normal, point):
    """Remove the horizontal robot-to-leaf radial component from a normal.

    The resulting normal lies in the plane orthogonal to the horizontal
    robot-to-leaf line: a leaf on +X is projected to x=0, and one on +Y to
    y=0.  The vertical component is retained.
    """
    normal=np.asarray(normal,dtype=float)
    if normal.shape!=(3,) or not np.isfinite(normal).all(): raise ValueError('invalid base normal')
    point=np.asarray(point,dtype=float)
    if point.shape!=(3,) or not np.isfinite(point).all(): raise ValueError('invalid base point')
    radial=point.copy();radial[2]=0.0
    radius=np.linalg.norm(radial)
    if radius<1e-6: raise ValueError('leaf point has no stable horizontal robot radial direction')
    radial/=radius
    projected=normal-radial*np.dot(normal,radial)
    length=np.linalg.norm(projected)
    if length<1e-6: raise ValueError('leaf normal is parallel to robot radial direction')
    return projected/length


def approach_from_positive_x(point, distance):
    """Pre-approach lies on base +X side; insertion moves along base -X."""
    point=np.asarray(point,dtype=float)
    if point.shape!=(3,) or not np.isfinite(point).all(): raise ValueError('invalid target point')
    if not np.isfinite(distance) or distance<=0: raise ValueError('invalid approach distance')
    return point+np.array([distance,0.0,0.0])


def approach_from_robot_right(point, distance):
    """Return a pre-approach point from the radial line's clockwise right side.

    In the project's observed robot view, the right-hand approach rotates the
    horizontal radial direction as (x,y) -> (-y,x). Insertion travels from this point toward the
    leaf, while the returned vector is also recorded for the motion stage.
    """
    point=np.asarray(point,dtype=float)
    if point.shape!=(3,) or not np.isfinite(point).all(): raise ValueError('invalid target point')
    if not np.isfinite(distance) or distance<=0: raise ValueError('invalid approach distance')
    radial=point.copy();radial[2]=0.0
    radius=np.linalg.norm(radial)
    if radius<1e-6: raise ValueError('target has no horizontal robot radial direction')
    radial/=radius
    direction=np.array([-radial[1],radial[0],0.0])
    return point+distance*direction,direction


def candidate(mask, depth, K, T, config):
    """Find a right-side leaf target at least the requested metric distance from every edge."""
    import cv2
    mask=np.asarray(mask,bool);depth=np.asarray(depth,float);K=np.asarray(K,float)
    if mask.shape!=depth.shape or mask.ndim!=2: raise ValueError('RGB mask and depth are not aligned')
    if mask.sum()<config['minimum_mask_area_px']: raise ValueError('mask too small')
    # Validate intrinsics and full transform before doing ray/plane calculations.
    valid=mask & np.isfinite(depth) & (depth>0.05) & (depth<3.0)
    mask_points(valid,depth,K,max_depth=3.0)
    transform_pose(np.zeros(3),np.eye(3),T)
    yy,xx=np.nonzero(mask)
    center_uv=np.array([xx.mean(),yy.mean()])
    split_x=float(np.median(xx))  # approximately equal area, not bounding-box halves
    grid_y,grid_x=np.indices(mask.shape)
    right=valid & (grid_x>=split_x)
    # Seed only estimates the target pixel; it is not accepted as the final 3-D point.
    row=int(yy[np.argmin(np.abs(yy-center_uv[1]))])
    edge_uv=np.array([np.flatnonzero(mask[row])[-1],row],dtype=float)
    clearance=float(config.get('minimum_edge_clearance_m',0.01))
    if not np.isfinite(clearance) or clearance<=0: raise ValueError('invalid minimum edge clearance')
    radius=float(config.get('local_normal_radius_px',8))
    band=float(config.get('local_normal_depth_band_m',0.02))
    if not np.isfinite([radius,band]).all() or radius<=0 or band<=0: raise ValueError('invalid local normal settings')
    ry,rx=np.nonzero(right)
    if len(rx)<20: raise ValueError('insufficient right-half depth')
    seed_z=float(np.median(depth[right]))
    edge_ray=np.linalg.solve(K,np.array([*edge_uv,1.]))
    center_ray=np.linalg.solve(K,np.array([*center_uv,1.]))
    coarse_length=np.linalg.norm((center_ray-edge_ray)*seed_z)
    if coarse_length<1e-8: raise ValueError('degenerate leaf center direction')
    seed_uv=edge_uv+min(1.,clearance/coarse_length)*(center_uv-edge_uv)
    for iteration in range(24):
        # Fit only a neighborhood of this target estimate, clipped to image-right half.
        nearest=int(np.argmin((rx-seed_uv[0])**2+(ry-seed_uv[1])**2))
        if np.hypot(rx[nearest]-seed_uv[0],ry[nearest]-seed_uv[1])>radius:
            raise ValueError('no right-half local depth near target')
        anchor_z=depth[ry[nearest],rx[nearest]]
        patch=right & ((grid_x-seed_uv[0])**2+(grid_y-seed_uv[1])**2<=radius**2)
        patch &= np.abs(depth-anchor_z)<band
        plane=leaf_plane(mask_points(patch,depth,K,max_depth=3.0),min_points=20,
                         max_residual_m=config['maximum_plane_residual_m'])
        normal=np.asarray(plane['normal']);origin=np.asarray(plane['center_m'])
        def intersect(pixel):
            ray=np.linalg.solve(K,np.array([*pixel,1.]))
            denom=float(normal@ray)
            if abs(denom)<1e-8: raise ValueError('view parallel to target-local plane')
            position=ray*float(normal@origin)/denom
            if position[2]<=0: raise ValueError('plane behind camera')
            return position
        edge=intersect(edge_uv);center=intersect(center_uv)
        direction=center-edge;length=float(np.linalg.norm(direction))
        if length<clearance: raise ValueError('right edge to leaf center shorter than minimum clearance')
        direction/=length
        contours,_=cv2.findContours(mask.astype(np.uint8),cv2.RETR_LIST,cv2.CHAIN_APPROX_NONE)
        boundary=np.concatenate([contour.reshape(-1,2) for contour in contours if len(contour)],axis=0).astype(float)
        boundary_points=np.asarray([intersect(pixel) for pixel in boundary])
        # Search from the image-right edge toward the leaf center and take the
        # rightmost point whose metric distance to every contour is sufficient.
        point=None;actual_clearance=0.0
        samples=max(200,int(np.ceil(length/0.0005)))
        for fraction in np.linspace(0,1,samples+1):
            trial=edge+fraction*length*direction
            projected=K@trial;pixel=projected[:2]/projected[2]
            px,py=np.rint(pixel).astype(int)
            if not (0<=py<mask.shape[0] and 0<=px<mask.shape[1]) or not mask[py,px] or not valid[py,px]:continue
            clearance_here=float(np.min(np.linalg.norm(boundary_points-trial,axis=1)))
            if clearance_here+1e-9>=clearance:
                point=trial;uv=pixel;actual_clearance=clearance_here;break
        if point is None: raise ValueError('no right-side target is at least the minimum clearance from every edge')
        uv=K@point;uv=uv[:2]/uv[2]
        if np.linalg.norm(uv-seed_uv)<=0.25: break
        seed_uv=0.5*seed_uv+0.5*uv
    else: raise ValueError('target-local plane iteration did not converge')
    x,y=np.rint(uv).astype(int)
    if not (0<=y<mask.shape[0] and 0<=x<mask.shape[1]) or not valid[y,x]:
        raise ValueError('inset target has no leaf depth')
    # Do not bridge background holes or disconnected parts of a mask.
    for fraction in np.linspace(0,1,32):
        p=edge+fraction*np.linalg.norm(point-edge)*direction;q=K@p;q=np.rint(q[:2]/q[2]).astype(int)
        if not (0<=q[1]<mask.shape[0] and 0<=q[0]<mask.shape[1]) or not mask[q[1],q[0]]:
            raise ValueError('inset segment leaves leaf mask')
    distance=cv2.distanceTransform(valid.astype(np.uint8),cv2.DIST_L2,5)
    if distance[y,x]<config['minimum_interior_radius_px']: raise ValueError('target too close to another edge or invalid depth')
    error=abs(float(depth[y,x])-point[2])
    if error>config.get('maximum_target_depth_error_m',0.005):
        raise ValueError('inset plane disagrees with measured target depth')
    base,_=transform_pose(point,np.eye(3),T)
    edge_base,_=transform_pose(edge,np.eye(3),T)
    normal_base_raw=np.asarray(T)[:3,:3]@normal
    normal_base=project_normal_base_radial_orthogonal(normal_base_raw,base)
    _,approach_direction=approach_from_robot_right(base,float(config.get('retreat_distance_m',.03)))
    edge_to_target=base-edge_base;edge_to_target/=np.linalg.norm(edge_to_target)
    return {'pixel_xy':[int(x),int(y)],'pixel_xy_subpixel':uv.tolist(),
            'position_camera_m':point.tolist(),'position_base_m':base.tolist(),
            'normal_base':normal_base.tolist(),'normal_base_raw':normal_base_raw.tolist(),
            'normal_projection':'robot_leaf_radial_orthogonal','robot_leaf_radial_unit':(base/np.linalg.norm(np.r_[base[:2],0.0])).tolist() if np.linalg.norm(base[:2])>1e-9 else None,
            'approach_direction_base':approach_direction.tolist(),'approach_rule':'right_side_quarter_turn_robot_leaf_radial','normal_camera':normal.tolist(),
            'edge_to_target_direction_base':edge_to_target.tolist(),
            'normal_region':'target_local_patch_in_image_right_half','right_half_split_x':split_x,
            'edge_pixel_xy':edge_uv.tolist(),'leaf_center_pixel_xy':center_uv.tolist(),
            'edge_position_camera_m':edge.tolist(),'edge_position_base_m':edge_base.tolist(),
            'leaf_center_on_plane_camera_m':center.tolist(),
            'inward_direction_camera':direction.tolist(),'minimum_edge_clearance_m':clearance,
            'actual_min_edge_distance_m':float(actual_clearance),
            'actual_edge_distance_m':float(np.linalg.norm(point-edge)),
            'target_depth_error_m':float(error),'target_position_method':'right_side_local_plane_minimum_edge_clearance',
            'normal_patch_center_pixel_xy':seed_uv.tolist(),'normal_patch_radius_px':radius,
            'normal_patch_depth_band_m':band,'normal_patch_anchor_depth_m':float(anchor_z),
            'normal_fit_iterations':iteration+1,
            'interior_radius_px':float(distance[y,x]),'plane_residual_m':plane['rms_residual_m'],
            'patch_point_count':plane['point_count']}


def associate(previous, current, threshold):
    """One-to-one spatial association; ambiguous matches are rejected, not guessed."""
    matches={};ambiguous=set()
    for i,p in enumerate(current):
        ids=[key for key,q in previous.items() if np.linalg.norm(np.array(p)-q)<=threshold]
        if len(ids)>1: ambiguous.add(i)
        elif len(ids)==1: matches[i]=ids[0]
    for key in set(matches.values()):
        indices=[i for i,k in matches.items() if k==key]
        if len(indices)>1: ambiguous.update(indices)
    return {i:key for i,key in matches.items() if i not in ambiguous},ambiguous
