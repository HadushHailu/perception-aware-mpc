"""Author augmented covariance recursion specialized to exact joint encoders.

The observer's joint error/cross blocks are zero after every measurement. The
batch Kalman gain is therefore obtained by conditioning on q first and solving
only the remaining 3-D grasp update. This is an algebraic specialization, not a
restriction on the optimized control feedback matrix.
"""
import casadi as ca


def exact_encoder_recursion(dynamics,measurement,params):
    n=10;v=ca.MX.sym('measurement_noise',10);w=ca.MX.sym('process_noise',10)
    x=ca.MX.sym('state',10);xp=ca.MX.sym('next_state',10);u=ca.MX.sym('control',7);p=ca.MX.sym('parameters',params['np'])
    sv=ca.MX.sym('augmented_covariance',210);sigma=ca.tril2symm(ca.MX(ca.Sparsity.lower(20),sv))
    kv=ca.MX.sym('feedback',70);k=ca.reshape(kv,7,10)
    f=dynamics(x,u,w,p);a=ca.substitute(ca.jacobian(f,x),w,ca.MX.zeros(10));b=ca.substitute(ca.jacobian(f,u),w,ca.MX.zeros(10))
    gamma=ca.substitute(ca.jacobian(f,w),w,ca.MX.zeros(10))
    y=measurement(xp,v,p);c=ca.substitute(ca.jacobian(y,xp),v,ca.MX.zeros(10));d=ca.substitute(ca.jacobian(y,v),v,ca.MX.zeros(10))
    error=sigma[n:,n:];pred=a@error@a.T+gamma@gamma.T
    grasp=pred[7:,7:];r=c[7:,7:];j=c[7:,:7];observation=d[7:,:]@d[7:,:].T
    innovation=r@grasp@r.T+observation;gain=ca.solve(innovation.T,r@grasp).T
    observer=ca.blockcat([[ca.MX.eye(7),ca.MX.zeros(7,3)],[-gain@j,gain]])
    aug=ca.blockcat([[a+b@k,b@k],[ca.MX.zeros(n,n),(ca.MX.eye(n)-observer@c)@a]])
    noise=ca.blockcat([[gamma,ca.MX.zeros(n,10)],[(observer@c-ca.MX.eye(n))@gamma,observer@d]])
    result=aug@sigma@aug.T+noise@noise.T
    packed=result[result.sparsity().makeDense()[0].get_lower()]
    return ca.Function('exact_encoder_augmented_recursion',[sv,kv,x,u,xp,p],[packed,ca.vec(observer)])
