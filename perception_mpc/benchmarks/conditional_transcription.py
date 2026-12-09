"""Author objective under exact encoders and Kalman orthogonality.

Let V=Cov(estimate deviation), P=Cov(estimation error). Orthogonality implies
Sigma=[[V+P,-P],[-P,P]]. Exact encoders leave only P's 3-D grasp block nonzero.
This avoids differentiating unused augmented covariance directions.
Explicit slacks preserve the author's variance inequalities. Eliminated slacks
take their pointwise optimum. The opt-in regularized variant instead evaluates
penalties at projected variance plus a positive floor; it is conservative and
smooth at zero variance, but is not the exact eliminated optimum.
"""
import casadi as ca
from utils import expectation_over_relu


def pack(matrix):return matrix[matrix.sparsity().makeDense()[0].get_lower()]


def conditional_transcription(dynamics,measurement,stage,terminal,hx,hu,parameters,n,dt,diffusion,settings,slack_output=None):
    controls=ca.MX.sym('controls',7,n);gains=ca.MX.sym('gains',70,n-1)
    initial=ca.MX.sym('initial_state',10);sigma0=ca.MX.sym('initial_augmented_covariance',210)
    pars=ca.reshape(parameters,63,n+1);ks=ca.horzcat(ca.MX.zeros(70),gains)
    # Small observer/estimate covariance step.
    pv=ca.MX.sym('grasp_covariance',6);pb=ca.tril2symm(ca.MX(ca.Sparsity.lower(3),pv))
    vv=ca.MX.sym('estimate_covariance',55);vhat=ca.tril2symm(ca.MX(ca.Sparsity.lower(10),vv))
    xp=ca.MX.sym('next_mean',10);p=ca.MX.sym('stage_parameters',63);kv=ca.MX.sym('gain',70)
    noise=ca.MX.sym('measurement_noise',10);out=measurement(xp,noise,p)
    c=ca.substitute(ca.jacobian(out,xp),noise,ca.MX.zeros(10));d=ca.substitute(ca.jacobian(out,noise),noise,ca.MX.zeros(10))
    r=c[7:,7:];robs=d[7:,:]@d[7:,:].T;prior=pb+diffusion**2*dt*ca.MX.eye(3)
    innovation=r@prior@r.T+robs;gain=ca.solve(innovation.T,r@prior).T
    error_map=ca.MX.eye(3)-gain@r;posterior=error_map@prior@error_map.T+gain@robs@gain.T
    root=ca.reshape(p[14:],7,7);innovation_cov=ca.diagcat(root@root.T,gain@innovation@gain.T)
    b=ca.vertcat(dt*ca.MX.eye(7),ca.MX.zeros(3,7));closed=ca.MX.eye(10)+b@ca.reshape(kv,7,10)
    next_v=closed@vhat@closed.T+innovation_cov
    step=ca.Function('conditional_covariance_step',[vv,pv,kv,xp,p],[pack(next_v),pack(posterior)])
    s0=ca.tril2symm(ca.MX(ca.Sparsity.lower(20),sigma0));project=ca.horzcat(ca.MX.eye(10),ca.MX.eye(10))
    vs=[project@s0@project.T];ps=[s0[17:,17:]];xs=[initial]
    for k in range(n):
        xs.append(dynamics(xs[-1],controls[:,k],ca.MX.zeros(10),pars[:,k]))
        vn,pn=step(pack(vs[-1]),pack(ps[-1]),ks[:,k],xs[-1],pars[:,k])
        vs.append(ca.tril2symm(ca.MX(ca.Sparsity.lower(10),vn)))
        ps.append(ca.tril2symm(ca.MX(ca.Sparsity.lower(3),pn)))
    errors=[ca.diagcat(ca.MX.zeros(7,7),p_) for p_ in ps]
    sigmas=[ca.blockcat([[v_+p_,-p_],[-p_,p_]]) for v_,p_ in zip(vs,errors)]
    xt=ca.MX.sym('constraint_state',10);pt=ca.MX.sym('constraint_parameters',63);constraint=hx(xt,ca.MX.zeros(0),pt)
    constraint_info=ca.Function('object_constraint_info',[xt,pt],[constraint,ca.jacobian(constraint,xt)])
    explicit=settings.get('variance_slacks','eliminated')=='explicit'
    bxvar=ca.MX.sym('state_variance_slacks',int(constraint.numel()),n)
    buvar=ca.MX.sym('control_variance_slacks',14,n-1)
    objective=settings['gain_regularization']*ca.sumsqr(gains);betas_x=[];betas_u=[];projected_x=[];projected_u=[]
    for k in range(n):
        k_=ca.reshape(ks[:,k],7,10);state_cov=vs[k]+errors[k];control_cov=k_@vs[k]@k_.T
        joint=ca.blockcat([[state_cov,vs[k]@k_.T],[k_@vs[k],control_cov]])
        objective+=stage(xs[k],controls[:,k],pack(joint),ca.MX.zeros(0),ca.MX.zeros(0),pars[:,k])
        mu,jac=constraint_info(xs[k+1],pars[:,k+1]);projected_x.append(ca.diag(jac@(vs[k+1]+errors[k+1])@jac.T))
        variance=bxvar[:,k] if explicit else projected_x[-1]+settings['variance_floor'] if settings.get('variance_slacks')=='regularized' else ca.fmax(projected_x[-1],settings['variance_floor'])
        betas_x.append(variance);objective+=settings['state_violation_penalty']*ca.sum1(expectation_over_relu(mu,ca.sqrt(variance)))
        if k>0:
            projected_u.append(ca.vertcat(ca.diag(control_cov),ca.diag(control_cov)))
            variance_u=buvar[:,k-1] if explicit else projected_u[-1]+settings['variance_floor'] if settings.get('variance_slacks')=='regularized' else ca.fmax(projected_u[-1],settings['variance_floor'])
            betas_u.append(variance_u);mu_u=hu(controls[:,k],ca.MX.zeros(0),pars[:,k])
            objective+=settings['control_violation_penalty']*ca.sum1(expectation_over_relu(mu_u,ca.sqrt(variance_u)))
    objective+=terminal(xs[-1],pack(vs[-1]+errors[-1]),ca.MX.zeros(0),ca.MX.zeros(0),pars[:,-1])
    xall=ca.horzcat(*xs);sall=ca.horzcat(*[pack(s) for s in sigmas]);bu=ca.horzcat(*betas_u);bx=ca.horzcat(*betas_x)
    full=ca.veccat(xall,controls,sall,gains,bu,bx)
    if slack_output is not None:
        projected=ca.veccat(ca.horzcat(*projected_u),ca.horzcat(*projected_x))
        slack_output.update(variables=ca.veccat(buvar,bxvar) if explicit else ca.MX.zeros(0),
                            constraints=projected-ca.veccat(bu,bx) if explicit else ca.MX.zeros(0),
                            initial=ca.fmax(projected,settings['variance_floor']))
    return controls,gains,initial,sigma0,xall,full,objective
