"""Independent NumPy reconstruction of the frozen single-agent representation.
Used for audit only. Constants come from the pinned config, not the review report.
"""
import numpy as np
from scipy.spatial.transform import Rotation

def preprocess(rgb, depth, height=192, width=320):
    color, z = rgb["pixels"], depth["pixels"]
    iy = np.arange(height)*color.shape[0]//height
    ix = np.arange(width)*color.shape[1]//width
    color = color[iy[:, None], ix[None, :]]
    if rgb["encoding"] == "rgb8":
        color = color[..., ::-1]
    yy = np.arange(height)*z.shape[0]//height
    xx = np.arange(width)*z.shape[1]//width
    z = z[yy[:, None], xx[None, :]]
    scale = 1000 if depth["encoding"] == "16UC1" else 1
    normalized = np.minimum(z, z.dtype.type(20*scale)).astype(np.float32)/(20*scale)
    output = np.empty((1, 4, height, width), dtype=np.float32)
    output[0, :3] = color.transpose(2, 0, 1)
    output[0, :3] /= 255
    output[0, 3] = normalized
    return output

def lattice():
    ids = np.arange(14, -1, -1)
    # Match the official float32 lattice storage, while deriving angles independently.
    yaw = np.deg2rad((ids % 5-2)*18).astype(np.float32)
    pitch = np.deg2rad((ids//5-1)*20).astype(np.float32)
    matrices = Rotation.from_euler("ZYX", np.c_[yaw.astype(float), -pitch.astype(float), np.zeros(15)]).as_matrix().astype(np.float32)
    return yaw, pitch, matrices

def observation(pose, reference_acc):
    rot = Rotation.from_quat(pose["quaternion_xyzw"]).as_matrix()
    values = np.r_[rot.T@pose["velocity"], rot.T@reference_acc].astype(np.float32)[None]
    values /= np.float32(6)
    body = values.reshape(1, 2, 3)[:, None]
    transformed = body @ lattice()[2][None]
    return transformed.reshape(1, 15, 6).transpose(0, 2, 1).reshape(1, 6, 3, 5).copy()

def decode(outputs, pose, rotation_bc=None):
    end, target, cost, score, duration = (np.asarray(outputs[k]) for k in ("endstate", "target", "cost", "score", "time"))
    shapes = [(1,9,3,5),(1,3,3,5),(1,3,5),(1,3,5),(1,3,5)]
    for a, shape in zip((end,target,cost,score,duration),shapes):
        if a.shape != shape or not np.isfinite(a).all():
            raise ValueError("invalid policy output shape/value")
    if np.any(duration <= 0) or np.any(duration > 1) or np.any(score < 0) or np.any(score > 1):
        raise ValueError("invalid normalized duration/score")
    rot = Rotation.from_quat(pose["quaternion_xyzw"]).as_matrix()
    if rotation_bc is not None:
        rot = rot @ np.asarray(rotation_bc)
    e = end.reshape(9, 15).T
    yaw, pitch, matrices = lattice()
    alpha, beta = yaw + e[:,0]*(np.pi/12), pitch+e[:,1]*(np.pi/12)
    radius = (e[:,2]+1)*5
    p = np.c_[np.cos(beta)*np.cos(alpha)*radius,np.cos(beta)*np.sin(alpha)*radius,np.sin(beta)*radius]
    v = (matrices @ (e[:,3:6]*6)[...,None])[...,0]
    a = (matrices @ (e[:,6:9]*6)[...,None])[...,0]
    body = np.c_[p,v,a]
    row, col, depth = target.reshape(3,15)
    u = (col + (np.arange(15)%5).astype(np.float32))*64
    vv = (row + (np.arange(15)//5).astype(np.float32))*64
    ray = np.array([depth,depth*(160-u)/160,depth*(96-vv)/160])
    world = rot @ ray + pose["position"][:,None]
    return {"endstate_body":body,"target_world":world,"pixel_uv":np.c_[u,vv],
            "axis_depth":depth,"duration":duration.reshape(15)*(10/3),
            "cost":cost.reshape(15).copy(),"score":score.reshape(15).copy(),
            "lattice_id":np.arange(14,-1,-1),"rotation_wc":rot}
