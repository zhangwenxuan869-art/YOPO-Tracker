"""Unmodified E0 methods with CPU postprocessing and externally supplied GPU outputs."""
import runpy,sys
from pathlib import Path
import numpy as np

def make_node(source,repo,namespace=None,settings_override=None):
    import torch
    torch.set_num_threads(1);available=torch.cuda.is_available;loader=torch.load
    torch.cuda.is_available=lambda:False
    torch.load=lambda *a,**kw:loader(*a,**dict(kw,map_location='cpu'))
    sys.path.insert(0,str(Path(repo)/'YOPO'))
    m=runpy.run_path(str(Path(repo)/'YOPO/test_yopo_ros.py'),run_name=f'd2_private_e0_{source}')
    cls=m['YopoNet'];cls.warm_up=lambda self:None;original_nms=cls.NMS
    def observe(self,cost,score,targets):
        selected,accepted=original_nms(self,cost,score,targets)
        self._d2_nms={'selected_id':int(selected),'accepted':bool(accepted),'selected_score':float(score[selected]),'selected_point':targets[:,selected].tolist()}
        return selected,accepted
    cls.NMS=observe
    original_start=cls.start_state
    def start(self):
        override=getattr(self,'_d2_start_override',None)
        return original_start(self) if override is None else (override[0].copy(),override[1].copy())
    cls.start_state=start
    class Provider:
        current=None;expected_x=None;expected_obs=None;recorder=None
        def load_state_dict(self,*a,**kw):pass
        def to(self,*a,**kw):return self
        def eval(self):return self
        def __call__(self,x,obs):
            assert np.array_equal(x.cpu().numpy(),self.expected_x),'preprocessed input differs'
            np.testing.assert_allclose(obs.cpu().numpy(),self.expected_obs,atol=1e-6,rtol=1e-6)
            values=tuple(torch.from_numpy(self.current[k]) for k in ['endstate','target','cost','score','time'])
            if self.recorder:self.recorder.supply(x,obs,values)
            return values
    provider=Provider();cls.__init__.__globals__['YopoNetwork']=lambda:provider
    cfg={'use_tensorrt':False,'pitch_angle_deg':0,'odom_topic':f'/d2_unused/drone_{source}/odom','depth_topic':f'/d2_unused/drone_{source}/depth','rgb_topic':f'/d2_unused/drone_{source}/rgb','ctrl_topic':f'/drone_{source}/so3_control/pos_cmd','image_fps':30,'simulation':True,'conf_thresh':.9,'ekf_thresh':2.,'plan_from_reference':False,'verbose':False,'visualize':False}
    if settings_override:cfg.update(settings_override)
    from rclpy.node import Node
    node_init=Node.__init__
    if namespace is not None:
        def scoped_init(self,name,*args,**kwargs):
            kwargs.update(namespace=namespace,use_global_arguments=False)
            return node_init(self,f'd2_actor_{source}',*args,**kwargs)
        Node.__init__=scoped_init
    try:node=cls(cfg,str(Path(repo)/'YOPO/saved/YOPO_1/epoch50.pth'))
    finally:torch.cuda.is_available=available;torch.load=loader;Node.__init__=node_init
    node.device='cpu';node.timer_ctrl.cancel();node.destroy_subscription(node.respawn_sub)
    return node,provider,cls,cfg
