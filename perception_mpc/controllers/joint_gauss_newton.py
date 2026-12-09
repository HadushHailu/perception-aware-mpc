"""Numerical curvature approximation; retains the full belief NLP gradients."""
import casadi as ca
import numpy as np


def nominal_residuals(policy,graph):
    """Residuals for mean task costs, controls and feedback regularization.

    Expected covariance costs remain in the NLP but are omitted from this
    curvature approximation. Nonlinear constraint curvature is also omitted.
    """
    n=policy.n;s=policy.settings
    parameters=ca.reshape(graph['p'][:63*(n+1)],63,n+1)
    controls=ca.reshape(graph['z'][:7*n],7,n)
    residuals=[]
    for k in range(n+1):
        x=graph['means'][:,k];par=parameters[:,k]
        point,rotation,*_=policy.fk(x[:7]);target,target_rotation,*_=policy.fk(par[:7])
        obj=point+rotation@x[7:]
        residuals.extend([np.sqrt(s['position_weight'])*(obj-target),
            np.sqrt(s['orientation_weight']/2)*ca.vec(rotation-target_rotation),
            np.sqrt(s['joint_reference_weight'])*(x[:7]-par[:7])])
        if k<n:
            residuals.extend([np.sqrt(s['velocity_reference_weight'])*(controls[:,k]-par[7:14]),
                np.sqrt(policy.joint_settings['gain_regularization'])*graph['gains'][:,k]])
    return ca.vertcat(*residuals)


def gauss_newton_hessian(x,p,residuals,objective,constraints,jit_options=None):
    """Supply IPOPT with PSD J'J while keeping actual first-order NLP data."""
    lf=ca.MX.sym('objective_multiplier');lg=ca.MX.sym('constraint_multipliers',int(constraints.numel()))
    jacobian=ca.jacobian(residuals,x)
    matrix=lf*(2*jacobian.T@jacobian+1e-8*ca.MX.eye(int(x.numel())))
    options={} if jit_options is None else dict(jit=True,jit_name='joint_gn_jit',jit_options=jit_options)
    return ca.Function('nlp_hess_l',[x,p,lf,lg],[ca.triu(matrix)],
        ['x','p','lam_f','lam_g'],['hess_gamma_x_x'],options)
