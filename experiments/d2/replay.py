"""Cross-process replay of actual original callbacks and explicit online adapter transitions."""
import argparse,hashlib,inspect,json
from pathlib import Path
import numpy as np
from .legacy_factory import make_node
from coop.control import native_search_hold
from .legacy_state import snapshot,restore
from .activation import activate_candidate
from experiments.d0_reaudit.trace import state,differences,read_blob,read_array
from experiments.d0_reaudit.math import preprocess
from experiments.d0_reaudit.cdr import image

def main():
    p=argparse.ArgumentParser();p.add_argument('--trace',required=True);p.add_argument('--repo',required=True);p.add_argument('--out',required=True);p.add_argument('--forward',choices=['recorded','single','batch'],default='recorded');p.add_argument('--dataset');p.add_argument('--image-cache');a=p.parse_args()
    if a.forward=='batch' and not a.dataset:p.error('--dataset required for genuine distinct batch companions')
    root=Path(a.trace);events=[json.loads(s) for s in (root/'events.jsonl').read_text().splitlines()]
    assert events[-1]['kind']=='session_end' and events[-1]['clean']
    assert hashlib.sha256((root/'messages.bin').read_bytes()).hexdigest()==events[-1]['data_sha256']
    assert all(e['seq']==i for i,e in enumerate(events))
    meta=events[0]['metadata'];source=meta['source']
    policy_path=root.parent/'policies.jsonl'
    expected_nms={};needed_keys={tuple(e['tag']['key'])for e in events if e['kind']=='candidate_begin'}
    if policy_path.exists():
        with policy_path.open()as f:
            for line in f:
                if not line.endswith('\n'):break  # live file may be appending after this closed prefix
                record=json.loads(line)
                if record['capture_ns']>events[-1]['wall_ns']:break
                if tuple(record['key'])in needed_keys and record.get('selection'):expected_nms[tuple(record['key'])]=record['selection']
    nms_checks=0
    import torch,rclpy
    from rclpy.time import Time
    from rclpy.serialization import deserialize_message,serialize_message
    from rosidl_runtime_py.utilities import get_message
    rclpy.init(args=['--ros-args','-r',f'__node:=d2_replay_{source}'])
    node,provider,cls,cfg=make_node(source,a.repo,settings_override=meta["settings"])
    audit=None
    if a.forward!='recorded':
        from .forward_audit import ForwardAudit
        audit=ForwardAudit(a.repo,a.forward,source,a.dataset,a.image_cache)
        def actual_forward(self,x,obs):
            xx=x.cpu().numpy();oo=obs.cpu().numpy()
            assert np.array_equal(xx,self.expected_x),'actual RGBD preprocessing differs'
            np.testing.assert_allclose(oo,self.expected_obs,atol=1e-5,rtol=1e-4)
            audit.obs_max=max(audit.obs_max,float(np.max(abs(oo-self.expected_obs))))
            # Use the actual input computed from our continuously evolved state.
            self.current=audit.outputs(xx,oo,self.current)
            return tuple(torch.from_numpy(self.current[k]) for k in ['endstate','target','cost','score','time'])
        provider.__class__.__call__=actual_forward
    compare=differences if audit is None else audit.compare
    local={'clocks':[],'commands':[]};commands=callbacks=policies=rollbacks=commits=0;saved=None;tag=None;prepared=None
    class Clock:
        def now(self):
            v=local['clocks'].pop(0);assert v['clock']=='node_ns';return Time(nanoseconds=v['value'])
    class Wall:
        def time(self):
            v=local['clocks'].pop(0);assert v['clock']=='wall_seconds';return v['value']
    class Publisher:
        def publish(self,msg):
            nonlocal commands
            expected=local['commands'].pop(0);native_search_hold(node,msg,meta.get('search_terminal_hold',False),meta.get('pva_feedback',False));msg.header.frame_id=meta['control_frame_id']
            actual=bytes(serialize_message(msg));expected_bytes=read_blob(root,expected['blob'])
            if audit is None:assert actual==expected_bytes,'actual command bytes differ'
            else:
                audit.byte_equal+=actual==expected_bytes
                audit.command(msg,deserialize_message(expected_bytes,get_message(expected['ros_type'])))
            if expected.get('tag') is not None:
                assert expected['tag']['key']==tag['key'] and expected['tag']['fingerprint']==tag['fingerprint']
            commands+=1
        def get_subscription_count(self):return 0
    class Null:
        def publish(self,msg):pass
        def get_subscription_count(self):return 0
    node.ctrl_pub=Publisher();node.target_pub=Null();node.ekf_pub=Null();node.get_clock=lambda:Clock()
    inspect.unwrap(cls.callback_images).__globals__['time']=Wall()
    try:
        ready=next(e for e in events if e['kind']=='node_ready');assert not compare(state(node),ready['state'])
        i=0
        while i<len(events):
            e=events[i];kind=e['kind']
            if kind=='candidate_begin':saved=snapshot(node);pending_tag=e['tag']
            elif kind=='adapter_assignment':
                ref=e['value']
                value=ref['scalar'] if 'scalar' in ref else read_array(root,ref['array']) if 'array' in ref else deserialize_message(read_blob(root,ref['blob']),get_message(ref['ros_type']))
                assert e['field'] in ['odom','desire_acc','desire_pos','desire_vel','ctrl_time','_d2_start_override'];setattr(node,e['field'],value)
            elif kind=='candidate_ready':
                prepared=snapshot(node);assert not compare(state(node),e['state'])
            elif kind=='candidate_defer':
                assert saved is not None;restore(node,saved);saved=None;assert not compare(state(node),e['state'])
            elif kind=='candidate_activate':
                assert prepared is not None;activate_candidate(node,prepared,e['new_trajectory']);prepared=None;tag=e['tag'];commits+=1
                assert not compare(state(node),e['state'])
            elif kind=='candidate_cancel':prepared=None
            elif kind=='candidate_commit':
                tag=pending_tag;commits+=1;assert not compare(state(node),e['state']);saved=None
            elif kind=='candidate_rollback':
                assert saved is not None;restore(node,saved);rollbacks+=1;assert not compare(state(node),e['state']);saved=None
            elif kind=='callback_begin':
                j=i+1
                while j<len(events) and events[j]['kind']!='callback_end':
                    assert events[j]['kind']!='callback_begin';j+=1
                assert j<len(events);end=events[j];inside=events[i+1:j]
                assert not compare(state(node),e['state']),('before',e['method'],compare(state(node),e['state'])[:3])
                local['clocks']=[v for v in inside if v['kind']=='clock'];local['commands']=[v for v in inside if v['kind']=='published_command']
                args=[deserialize_message(read_blob(root,v['blob']),get_message(v['ros_type'])) for v in e['arguments']]
                policy=next((v for v in inside if v['kind']=='policy'),None)
                if policy is not None:
                    dep,rgb=[image(read_blob(root,v['blob'])) for v in e['arguments']]
                    x=preprocess(rgb,dep);assert hashlib.sha256(x.tobytes()).hexdigest()==policy['input_rgbd']['sha256']
                    provider.expected_x=x;provider.expected_obs=read_array(root,policy['input_obs']);recorded={k:read_array(root,v) for k,v in policy['outputs'].items()}
                    provider.current=recorded;policies+=1
                getattr(node,e['method'])(*args)
                if policy is not None and tuple(pending_tag['key']) in expected_nms:
                    expected_selection=expected_nms[tuple(pending_tag['key'])]
                    assert node._d2_nms['selected_id']==expected_selection['selected_id'] and node._d2_nms['accepted']==expected_selection['accepted'],'adopted NMS discrete selection flip'
                    nms_checks+=1
                assert not local['clocks'] and not local['commands']
                delta=compare(state(node),end['state']);assert not delta,('after',e['method'],delta[:5])
                callbacks+=1;i=j
            i+=1
        assert saved is None
        if meta.get('prefix_boundary')=='after_callback_and_candidate_decision':assert prepared is None,'prefix ended with an undecided candidate'
        result={'status':'PASS','source':source,'world_id':meta['world_id'],'callbacks':callbacks,'policy_calls':policies,'actual_commands_equal_bytes':commands,'candidate_commits':commits,'candidate_rollbacks_recomputed':rollbacks,'per_frame_checkpoint_restoration':False,'state_restoration':'only locally computed active/pending buffers and rejected speculative rollback; never loaded recorded frame checkpoints','network_outputs':'recorded actual GPU service outputs; live/benchmark forward checks are separate','errors':[]}
        result['adopted_nms_discrete_checks']=nms_checks
        result['pending_candidate_at_prefix_end']=prepared is not None
        result['prefix_boundary_contract']=meta.get('prefix_boundary','legacy callback boundary')
        if audit is not None:
            result['actual_commands_equal_bytes']=audit.byte_equal
            result['forward_audit']=audit.summary()
            result['network_outputs']='actual GPU recomputation supplied into the original continuously evolving callbacks'
        Path(a.out).write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    finally:
        if audit is not None:audit.close()
        node.destroy_node();rclpy.try_shutdown()
if __name__=='__main__':main()
