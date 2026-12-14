"""M06 minimal per-agent input/result lifetime control; no peer or target truth."""
from collections import Counter,OrderedDict
from dataclasses import dataclass
from .types import Frame

@dataclass(frozen=True)
class Ticket:
    key:tuple
    fingerprint:str
    capture_ns:int
    freeze_ns:int
    cycle:int
    deadline_ns:int
    effective_ns:int

class InputGate:
    def __init__(self,synchronizer,capacity=2):
        self.sync=synchronizer;self.capacity=capacity;self.pending=OrderedDict();self.stats=Counter();self.last_capture=-1
    def freeze(self,frame,now_ns,cycle,deadline_ns,effective_ns):
        self.sync.require_current(frame,now_ns)
        if deadline_ns>effective_ns-10_000_000:raise ValueError('insufficient command dispatch margin')
        if frame.rgb.capture_ns<=self.last_capture:raise ValueError('exposure reused or result out of order')
        if len(self.pending)>=self.capacity:raise ValueError('inference queue full')
        ticket=Ticket(frame.key,frame.fingerprint,frame.rgb.capture_ns,int(now_ns),cycle,int(deadline_ns),int(effective_ns))
        self.pending[ticket.key]=(ticket,frame);self.last_capture=frame.rgb.capture_ns;self.stats['submitted']+=1
        return ticket
    def complete(self,key,fingerprint,now_ns):
        item=self.pending.get(tuple(key))
        if item is None:self.stats['unknown_or_reset_result']+=1;raise ValueError('result is not a pending input')
        ticket,frame=item
        if fingerprint!=ticket.fingerprint:self.stats['wrong_input_result']+=1;raise ValueError('wrong inference result binding')
        self.pending.pop(tuple(key))
        if now_ns>ticket.deadline_ns:self.stats['missed_internal_deadline']+=1;raise ValueError('inference deadline missed')
        self.sync.require_current(frame,now_ns,consume=True,max_age_ns=100_000_000);self.stats['accepted']+=1
        return ticket,frame
    def reset(self,epoch,barrier_ns,world_epoch=None):
        self.stats['cancelled_on_reset']+=len(self.pending);self.pending.clear();self.last_capture=-1
        self.sync.reset(epoch,barrier_ns,world_epoch)


def claim_result_slot(pending,busy,result):
    """Foreign/duplicate packets must not release a currently owned input slot."""
    key=tuple(result["key"]);context=pending.get(key)
    if context is None:raise LookupError("unknown_or_duplicate_response")
    if result["slot"]!=context[5]:raise ValueError("wrong_response_slot")
    if result["fingerprint"]!=context[0].fingerprint:raise ValueError("wrong_response_fingerprint")
    if result.get("input_digest")!=context[7]:raise ValueError("wrong_response_input_digest")
    pending.pop(key);busy.remove(context[5]);return context
