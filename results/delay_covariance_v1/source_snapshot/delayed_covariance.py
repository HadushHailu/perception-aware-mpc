"""Position output-feedback covariance with capture-to-delivery latency.

Bank historical estimation errors and their cross covariances. A measurement
corrects current estimation error using its correlation with the captured error;
it never directly corrects physical tracking error. Initial in-flight frames are
omitted: this is a truncated pipeline model, not an exact full-belief forecast.
"""
import numpy as np


def delivery_steps(delay_s,dt):
    if not np.isfinite(delay_s) or delay_s<0 or dt<=0:
        raise ValueError("Expected camera latency must be finite and nonnegative")
    return int(np.ceil(delay_s/dt-1e-9))


class DelayedCovarianceForecast:
    def __init__(self,initial,dt,feedback_gain,delay_steps,derivatives=0):
        if delay_steps<0 or int(delay_steps)!=delay_steps:
            raise ValueError("Delay steps must be a nonnegative integer")
        self.covariance=initial.copy()
        self.derivative=np.zeros((derivatives,6,6))
        self.feedback=dt*feedback_gain
        self.delay=int(delay_steps)
        self.captures=[]
        self.steps=0

    def step(self,process,information,dprocess=None,dinformation=None):
        p=self.covariance;dp=self.derivative
        count=len(dp)
        if dprocess is None:dprocess=np.zeros((count,3,3))
        if dinformation is None:dinformation=np.zeros(count)
        size=len(p)
        transition=np.eye(size)
        transition[:3,:3]*=1-self.feedback
        transition[:3,3:6]=np.eye(3)*self.feedback
        shared=np.zeros((size,3));shared[:6]=np.vstack([np.eye(3),np.eye(3)])
        prior=transition@p@transition.T+shared@process@shared.T
        dprior=np.einsum('ij,djk,lk->dil',transition,dp,transition)+np.einsum('ij,djk,lk->dil',shared,dprocess,shared)
        # Store the error of the newly captured state, correlated with current
        # tracking, current estimation, and all previous captures.
        expand=np.vstack([np.eye(size),np.eye(size)[3:6]])
        prior=expand@prior@expand.T
        dprior=np.einsum('ij,djk,lk->dil',expand,dprior,expand)
        self.captures.append((size,float(information),dinformation.copy()))
        arrived=self.steps-self.delay
        gain=np.zeros((3,3))
        if arrived>=0:
            index,info,dinfo=self.captures[arrived]
            v=prior[:,index:index+3];dv=dprior[:,:,index:index+3]
            captured=prior[index:index+3,index:index+3]
            dcaptured=dprior[:,index:index+3,index:index+3]
            inverse=np.linalg.inv(np.eye(3)+info*captured)
            dinverse=-np.einsum('ij,djk,kl->dil',inverse,dinfo[:,None,None]*captured+info*dcaptured,inverse)
            reduction=info*v@inverse@v.T
            dreduction=(dinfo[:,None,None]*(v@inverse@v.T)
                        +info*(np.einsum('dij,jk,lk->dil',dv,inverse,v)
                               +np.einsum('ij,djk,lk->dil',v,dinverse,v)
                               +np.einsum('ij,jk,dlk->dil',v,inverse,dv)))
            # Actual position does not change when the estimate is corrected.
            reduction[:3,:3]=0
            dreduction[:,:3,:3]=0
            gain=info*v[3:6]@inverse
            prior-=reduction;dprior-=dreduction
        self.covariance=(prior+prior.T)/2
        self.derivative=(dprior+dprior.transpose(0,2,1))/2
        self.steps+=1
        p=self.covariance;dp=self.derivative
        return {"tracking":p[:3,:3].copy(),"estimation":p[3:6,3:6].copy(),
                "cross":p[:3,3:6].copy(),"augmented":p[:6,:6].copy(),
                "dtracking":dp[:,:3,:3].copy(),"destimation":dp[:,3:6,3:6].copy(),
                "dcross":dp[:,:3,3:6].copy(),"gain":gain,
                "delivered_capture_step":arrived if arrived>=0 else None}
