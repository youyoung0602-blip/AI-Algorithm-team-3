"""Trim stroke endpoints; quality is always checked on the original target."""
import numpy as np
from shapely.geometry import LineString

def trim_paths(paths,distance):
    if distance<=0:return list(paths)
    result=[]
    for path in paths:
        q=np.asarray(path.coords,float);lengths=np.linalg.norm(np.diff(q,axis=0),axis=1)
        cumulative=np.r_[0.,np.cumsum(lengths)];total=cumulative[-1]
        if total<=2*distance+.001:continue
        start=distance;end=total-distance
        i=min(int(np.searchsorted(cumulative,start,side='right'))-1,len(lengths)-1)
        j=min(int(np.searchsorted(cumulative,end,side='right'))-1,len(lengths)-1)
        a=q[i]+(q[i+1]-q[i])*(start-cumulative[i])/max(lengths[i],1e-15)
        b=q[j]+(q[j+1]-q[j])*(end-cumulative[j])/max(lengths[j],1e-15)
        middle=q[(cumulative>start)&(cumulative<end)]
        result.append(LineString(np.vstack([a,middle,b])))
    return result
