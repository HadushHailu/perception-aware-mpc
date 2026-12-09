"""Paired whole-block percentile inference with explicit missingness."""
import numpy as np

def contrast(a,b,confidence=.95, *, weights):
 a,b=np.array(a,float),np.array(b,float);valid=np.isfinite(a)&np.isfinite(b);d=np.where(valid,a-b,0);den=weights@valid;dist=(weights@d)[den>0]/den[den>0]
 return {'pairs':int(valid.sum()),'mean_G_F':float(b[valid].mean()) if valid.any() else None,'mean_G_A':float(a[valid].mean()) if valid.any() else None,'difference_A_minus_F':float(d.sum()/valid.sum()) if valid.any() else None,'confidence':confidence,'interval':np.quantile(dist,[(1-confidence)/2,1-(1-confidence)/2]).tolist() if len(dist) else None}
