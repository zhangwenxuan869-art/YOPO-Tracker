"""Bounded complete callback prefix, including explicit adapter assignments/transactions."""
import inspect,time,hashlib
from .legacy_state import snapshot,restore
from experiments.d0_reaudit.trace import Store,state,ros_type

class Recorder:
    def __init__(self,node,out,metadata,seconds=30,context=lambda:None):
        self.node=node;self.context=context;self.until=time.monotonic()+seconds;self.transaction=False;self.pending_decision=False;self.pending_tag=None;self.active=seconds>0
        self.store=Store(out,{**metadata,'prefix_boundary':'after_callback_and_candidate_decision'}) if self.active else None
        self.methods={k:getattr(node,k) for k in ['callback_odometry','callback_images','callback_respawn','control_pub']}
        self.globals=inspect.unwrap(self.methods['callback_images']).__globals__;self.real_time=self.globals['time']
        self.real_get_clock=node.get_clock;owner=self
        class Time:
            def __getattr__(self,k):return getattr(owner.real_time,k)
            def time(self):
                value=owner.real_time.time()
                if owner.active and owner.store.callback is not None:owner.store.emit('clock',clock='wall_seconds',value=value)
                return value
        class Clock:
            def __init__(self,c):self.c=c
            def __getattr__(self,k):return getattr(self.c,k)
            def now(self):
                value=self.c.now()
                if owner.active and owner.store.callback is not None:owner.store.emit('clock',clock='node_ns',value=value.nanoseconds)
                return value
        self.globals['time']=Time();node.get_clock=lambda:Clock(owner.real_get_clock())
        for name,method in self.methods.items():setattr(node,name,self.wrap(name,method))
        real_pub=node.ctrl_pub
        class Publisher:
            def publish(self,msg):
                result=real_pub.publish(msg)
                if owner.active and result is not False:
                    from rclpy.serialization import serialize_message
                    owner.store.emit('published_command',ros_type=ros_type(msg),blob=owner.store.blob(serialize_message(msg)),tag=owner.context())
                return result
        node.ctrl_pub=Publisher()
        if self.active:self.store.emit('node_ready',state=state(node))
    def check(self):
        if self.active and not self.transaction and not self.pending_decision and time.monotonic()>=self.until:self.close()
    def wrap(self,name,method):
        def call(*args,**kwargs):
            self.check()
            if not self.active:return method(*args,**kwargs)
            from rclpy.serialization import serialize_message
            store=self.store
            if store.callback is not None:raise RuntimeError('nested original callback')
            store.callback=store.seq
            refs=[{'ros_type':ros_type(v),'blob':store.blob(serialize_message(v))} for v in args]
            store.emit('callback_begin',method=name,arguments=refs,state=state(self.node))
            result=method(*args,**kwargs)
            store.emit('callback_end',method=name,state=state(self.node));store.callback=None
            if name=='callback_images':store.images+=1
            return result
        return call
    def begin(self,tag):
        self.check();self.transaction=True;self.pending_tag=tag
        if self.active:self.store.emit('candidate_begin',tag=tag)
    def prepared(self,new_trajectory):
        self.pending_decision=True
        if self.active:self.store.emit('candidate_ready',new_trajectory=new_trajectory,state=state(self.node))
    def deferred(self):
        if self.active:self.store.emit('candidate_defer',state=state(self.node))
        self.transaction=False;self.check()
    def activated(self,tag,new_trajectory):
        if self.active:self.store.emit('candidate_activate',tag=tag,new_trajectory=new_trajectory,state=state(self.node))
        self.pending_decision=False;self.pending_tag=None;self.check()
    def cancelled(self,tag):
        if self.active:self.store.emit('candidate_cancel',tag=tag)
        self.pending_decision=False;self.pending_tag=None;self.check()
    def finish(self,accepted):
        if self.active:self.store.emit('candidate_commit' if accepted else 'candidate_rollback',state=state(self.node))
        self.transaction=False;self.check()
    def assign(self,field,value):
        setattr(self.node,field,value)
        if not self.active:return
        from rclpy.serialization import serialize_message
        if field=='odom':ref={'ros_type':ros_type(value),'blob':self.store.blob(serialize_message(value))}
        elif value is None or isinstance(value,(int,float,bool)):ref={'scalar':value}
        else:ref={'array':self.store.array(value)}
        self.store.emit('adapter_assignment',field=field,value=ref)
    def supply(self,x,obs,outputs):
        if self.active:
            a=x.detach().cpu().numpy()
            self.store.emit('policy',input_rgbd={'dtype':a.dtype.str,'shape':list(a.shape),'sha256':hashlib.sha256(a.tobytes()).hexdigest()},input_obs=self.store.array(obs.detach().cpu().numpy()),outputs={k:self.store.array(v.detach().cpu().numpy()) for k,v in zip(['endstate','target','cost','score','time'],outputs)})
    def close(self):
        if self.active:
            if self.pending_decision:self.store.emit('candidate_cancel',tag=self.pending_tag,reason='process_shutdown_abandons_unactivated_buffer')
            self.pending_decision=False;self.pending_tag=None
            self.store.close(not self.transaction and getattr(self.store,'callback',None) is None);self.active=False
