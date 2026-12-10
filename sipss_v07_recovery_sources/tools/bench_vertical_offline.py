"""Noncausal barometric trend for saved laboratory recordings only.
No MCU connection, no motion decisions, no threshold events.
"""
import numpy as np

def vertical_trend(t, h, window_s=3.0):
    """Centered linear fit to actual samples; no bridging long gaps.
    Returns slope, model standard error and sample count at measured times.
    Requires future measurements, so deliberately unsuitable for live control.
    """
    t=np.asarray(t,float);h=np.asarray(h,float)
    if not np.isfinite(window_s) or window_s<=0:raise ValueError('window must be positive')
    if t.shape!=h.shape or t.ndim!=1 or not np.isfinite(t).all() or np.any(np.diff(t)<=0):
        raise ValueError('Invalid time or height arrays')
    v=np.full_like(h,np.nan);se=v.copy();n=v.copy()
    ids=np.flatnonzero(np.isfinite(h));tt=t[ids]
    if len(tt)<5:return v,se,n
    typical=np.median(np.diff(tt));gap=max(.75,3*typical)
    blocks=np.split(ids,np.flatnonzero(np.diff(tt)>gap)+1)
    for ix in blocks:
        ts=t[ix];hs=h[ix]
        for k,i in enumerate(ix):
            # Require the complete centered window, with observations on both sides.
            if ts[k]-window_s/2<ts[0] or ts[k]+window_s/2>ts[-1]:continue
            lo=np.searchsorted(ts,ts[k]-window_s/2);hi=np.searchsorted(ts,ts[k]+window_s/2,'right')
            x=ts[lo:hi];y=hs[lo:hi]
            if len(x)<5 or not (np.any(x<ts[k]) and np.any(x>ts[k])):continue
            dx=x-x.mean();den=dx@dx
            if den<=0:continue
            slope=dx@(y-y.mean())/den;res=y-y.mean()-slope*dx
            v[i]=slope;se[i]=np.sqrt((res@res)/(len(x)-2)/den);n[i]=len(x)
    return v,se,n
