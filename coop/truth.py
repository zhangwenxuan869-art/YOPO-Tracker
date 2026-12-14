"""Evaluator-only interpolation; reset barriers are never crossed."""
import numpy as np

def bracket(stamps,capture_ns,barriers=(),max_span_ns=150_000_000):
    t=np.asarray(stamps,dtype=np.int64);stamp=int(capture_ns)
    if not len(t):return None,"empty_truth"
    if np.any(np.diff(t)<=0):raise ValueError("truth times must be strictly ordered")
    i=int(np.searchsorted(t,stamp))
    if i<len(t) and t[i]==stamp:return (i,i,0.),None
    if i==0 or i==len(t):return None,"outside_truth_range"
    if np.searchsorted(barriers,t[i-1],side="right")!=np.searchsorted(barriers,t[i],side="right"):
        return None,"cross_reset_truth"
    if t[i]-t[i-1]>max_span_ns:return None,"truth_gap"
    return (i-1,i,float((stamp-t[i-1])/(t[i]-t[i-1]))),None
