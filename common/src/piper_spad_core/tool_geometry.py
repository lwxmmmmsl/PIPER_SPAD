"""Simulated tool pose convention, not a physical SPAD calibration."""
import numpy as np

def orientation_from_normal(normal_base,rear_direction_base=None,edge_point_base=None,target_point_base=None):
    """Construct the desired *gripper_base* frame.

    The requested convention is explicit: local +Y follows the leaf normal
    and local +X points from the selected leaf edge toward the target point.
    ``rear_direction_base`` is retained as a backwards-compatible fallback
    name; callers should pass ``edge_to_target_direction_base``.
    """
    y=np.asarray(normal_base,dtype=float)
    if y.shape!=(3,) or not np.isfinite(y).all() or np.linalg.norm(y)<1e-8:
        raise ValueError('Invalid leaf normal')
    y=y/np.linalg.norm(y)
    if edge_point_base is not None and target_point_base is not None:
        edge=np.asarray(edge_point_base,dtype=float);target=np.asarray(target_point_base,dtype=float)
        if edge.shape!=(3,) or target.shape!=(3,) or not np.isfinite(edge).all() or not np.isfinite(target).all():
            raise ValueError('Invalid edge/target point')
        # 将边缘点投影到经过 target、法向为叶片法向的平面，再从投影点指向 target。
        projected=edge-y*np.dot(edge-target,y)
        x=target-projected
    elif rear_direction_base is not None:
        x=np.asarray(rear_direction_base,dtype=float)
        if x.shape!=(3,) or not np.isfinite(x).all() or np.linalg.norm(x)<1e-8: raise ValueError('Invalid edge-to-target direction')
        x=x/np.linalg.norm(x);x=x-y*np.dot(x,y)
    else:
        x=np.array([1.,0.,0.]);x=x-y*np.dot(x,y)
    if np.linalg.norm(x)<1e-6:
        x=np.array([0.,0.,1.]);x=x-y*np.dot(x,y)
    x/=np.linalg.norm(x);z=np.cross(x,y);z/=np.linalg.norm(z)
    return np.column_stack([x,y,z])


def tcp_orientation_from_normal(normal_base):
    """Stable TCP frame whose local +Z points along a supplied base normal."""
    z=np.asarray(normal_base,dtype=float)
    if z.shape!=(3,) or not np.isfinite(z).all() or np.linalg.norm(z)<1e-8: raise ValueError('Invalid TCP normal')
    z/=np.linalg.norm(z); x=np.array([1.,0.,0.]);x=x-z*np.dot(x,z)
    if np.linalg.norm(x)<1e-6:x=np.array([0.,0.,1.]);x=x-z*np.dot(x,z)
    x/=np.linalg.norm(x);y=np.cross(z,x)
    return np.column_stack([x,y,z])

def tcp_orientation_from_axis(direction_base,local_axis='x'):
    """Construct a TCP frame with the selected local axis along a base vector."""
    d=np.asarray(direction_base,dtype=float);d/=np.linalg.norm(d)
    if d.shape!=(3,) or not np.isfinite(d).all() or np.linalg.norm(d)<1e-8: raise ValueError('Invalid TCP axis direction')
    if local_axis=='x':
        x=d; y=np.array([0.,0.,1.]); y=y-x*np.dot(y,x)
        if np.linalg.norm(y)<1e-6:y=np.array([0.,1.,0.]);y=y-x*np.dot(y,x)
        y/=np.linalg.norm(y); z=np.cross(x,y)
    elif local_axis=='z':
        return tcp_orientation_from_normal(d)
    else: raise ValueError('Unsupported TCP local axis: '+str(local_axis))
    return np.column_stack([x,y,z])

def normal_preserving_rotations(normal_base,angles_deg,rear_direction_base=None,edge_point_base=None,target_point_base=None):
    """Yield gripper_base orientations using the current target convention."""
    from scipy.spatial.transform import Rotation
    base=orientation_from_normal(normal_base,rear_direction_base,edge_point_base,target_point_base)
    for angle in angles_deg:
        if not np.isfinite(angle):raise ValueError('Nonfinite normal rotation angle')
        yield float(angle),base@Rotation.from_euler('y',angle,degrees=True).as_matrix()


def wrist_rotated_tool_orientation(rotation,flange_to_tool_rotation,axis,angle_deg):
    """Change wrist orientation about joint6 axis, with TCP translation solved separately."""
    from scipy.spatial.transform import Rotation
    axis=np.asarray(axis,dtype=float);axis=axis/np.linalg.norm(axis)
    offset=np.asarray(flange_to_tool_rotation)
    return rotation@offset.T@Rotation.from_rotvec(axis*np.deg2rad(angle_deg)).as_matrix()@offset
