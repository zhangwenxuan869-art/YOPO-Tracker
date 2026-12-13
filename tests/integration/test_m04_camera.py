import numpy as np
from scipy.spatial.transform import Rotation
from coop.types import Pose
from sim_lite.sensors import Calibration,linearize_depth
from sim_lite.bullet_world import BulletWorld

def test_analytic_projection_and_independent_opengl_matrix():
    k=Calibration();world=BulletWorld()
    try:
        pose=Pose(0,[1.,-2.,3.],Rotation.from_euler("ZYX",[.5,.2,.3]).as_quat(),[0,0,0])
        R=Rotation.from_quat(pose.quaternion_xyzw).as_matrix();c=pose.position+R@k.mount
        local=np.array([[2.,0,0],[5.,1,.5],[10.,-2,-1.]])
        points=local@R.T+c
        uv,z,valid=k.project(points,pose)
        np.testing.assert_allclose(k.unproject(uv,z,pose),points,atol=1e-12)
        image=world.capture(pose,k)
        clip=(image["projection"]@image["view"]@np.c_[points,np.ones(len(points))].T).T
        ndc=clip[:,:3]/clip[:,3,None]
        gl=np.c_[(ndc[:,0]+1)*k.width/2-.5,(1-ndc[:,1])*k.height/2-.5]
        assert np.max(abs(gl-uv))<.5
    finally:world.close()

def test_real_renderer_depth_planes_borders_color_and_rotations():
    world=BulletWorld()
    try:
        for k in (Calibration(),Calibration.release_compatibility()):
            for d in (2.,5.,10.):
                for angles in ((0,0,0),(.4,.15,.3)):
                    world.reset()
                    pose=Pose(0,[1.,2.,3.],Rotation.from_euler("ZYX",angles).as_quat(),[0,0,0])
                    R=Rotation.from_quat(pose.quaternion_xyzw).as_matrix();c=pose.position+R@k.mount
                    world.box(c+R@np.array([d+.01,0,0]),[.01,30,30],R,color=(1,0,0,1))
                    image=world.capture(pose,k)
                    region=image["depth_axis_m"][k.height//2-2:k.height//2+3,k.width//2-2:k.width//2+3]
                    assert np.max(abs(region-d))<.01
                    assert np.max(abs(image["depth_axis_m"][:,[0,-1]]-d))<.01
                    assert image["valid"].all()
                    assert image["rgba"][k.height//2,k.width//2,0]>image["rgba"][k.height//2,k.width//2,2]
        world.reset();black=world.capture(Pose(0,[0,0,0],[0,0,0,1],[0,0,0]))
        assert not black["valid"].any()
    finally:world.close()

def test_marker_raster_projection_and_independent_camera_perturbation():
    world=BulletWorld();k=Calibration()
    try:
        point=np.array([5.,.8,2.4]);uid=world.sphere(point,.15)
        poses=[Pose(0,[0,0,2],[0,0,0,1],[0,0,0]),Pose(0,[0,1,2],[0,0,0,1],[0,0,0]),Pose(0,[0,-1,2],[0,0,0,1],[0,0,0])]
        images=[world.capture(p,k) for p in poses]
        for pose,img in zip(poses,images):
            ys,xs=np.where((img["evaluation_segmentation"]&0xffffff)==uid)
            assert len(xs)>0
            expected,_,_=k.project(point,pose)
            assert np.linalg.norm(np.array([xs.mean(),ys.mean()])-expected)<=1
        before=images[1]["rgba"].copy();world.capture(Pose(0,[.2,0,2],[0,0,0,1],[0,0,0]),k)
        np.testing.assert_array_equal(world.capture(poses[1],k)["rgba"],before)
    finally:world.close()


def test_slanted_wall_matches_independent_ray_plane_depth():
    world=BulletWorld();k=Calibration()
    try:
        pose=Pose(0,[0,0,2],[0,0,0,1],[0,0,0])
        R=Rotation.from_euler("z",.25).as_matrix()
        center=np.array([5.,0,2.1]);world.box(center,[.01,20.,20.],R)
        image=world.capture(pose,k);n=R[:,0];eye=pose.position+k.mount
        yy,xx=np.mgrid[0:k.height,0:k.width]
        rays=np.stack([np.ones_like(xx),(k.cx-xx)/k.fx,(k.cy-yy)/k.fy],axis=-1)
        expected=np.dot(n,center-.01*n-eye)/(rays@n)
        assert image["valid"].all()
        assert np.max(abs(image["depth_axis_m"]-expected))<.01
    finally:world.close()
