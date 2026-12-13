"""Audit sampling with explicit full-time strata and additional continuous windows."""
import numpy as np

def stratified_indices(times,count,required=()):
    times=np.asarray(times,dtype=np.int64)
    if times.ndim!=1 or len(times)<count or np.any(np.diff(times)<=0):
        raise ValueError("ordered unique timeline required")
    chosen={int(i) for i in required}
    if any(i<0 or i>=len(times) for i in chosen) or len(chosen)>count:
        raise ValueError("required samples exceed quota or timeline")
    # Allocate the REMAINING quota to bins over the full time axis, rather than
    # constructing a count-sized linspace and stopping when early bins fill.
    remaining=count-len(chosen)
    edges=np.linspace(float(times[0]-times[0]),float(times[-1]-times[0]+1),remaining+1)
    relative=times-times[0]
    for lo,hi in zip(edges[:-1],edges[1:]):
        candidates=np.flatnonzero((relative>=lo)&(relative<hi))
        candidates=[int(i) for i in candidates if int(i) not in chosen]
        if candidates:
            center=(lo+hi)/2
            chosen.add(min(candidates,key=lambda i:(abs(float(relative[i])-center),i)))
    # Empty/occupied bins: fill the largest remaining temporal gap.
    while len(chosen)<count:
        available=[i for i in range(len(times)) if i not in chosen]
        if not chosen:chosen.add(available[len(available)//2]);continue
        chosen.add(max(available,key=lambda i:(min(abs(int(times[i]-times[j])) for j in chosen),-i)))
    return sorted(chosen)

def continuous_windows(frame_numbers,events,before=25,after=50):
    indices=set(map(int,frame_numbers));windows=[]
    for label,center in events:
        selected=[n for n in range(max(min(indices),center-before),min(max(indices),center+after)+1) if n in indices]
        if selected:
            if selected!=list(range(selected[0],selected[-1]+1)):raise ValueError("source continuous window has a missing frame")
            windows.append({"label":label,"first":selected[0],"last":selected[-1],"count":len(selected),"frames":selected})
    return windows
