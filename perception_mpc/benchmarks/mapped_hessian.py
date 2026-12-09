"""Exact Lagrangian Hessian from a reusable one-direction AD kernel.

Mapping Hessian-vector products over the identity avoids enormous generated
batched-AD source files. No finite differences or gain restrictions are used.
"""
import casadi as ca


def mapped_lagrangian_hessian(x,p,objective,constraints,batch_size=8,jit_options=None):
    lamf=ca.MX.sym('objective_multiplier');lamg=ca.MX.sym('constraint_multipliers',int(constraints.numel()))
    n=int(x.numel());batch=min(int(batch_size),n)
    if batch<1:raise ValueError('Positive derivative batch size required')
    count=(n+batch-1)//batch
    direction=ca.MX.sym('direction',n,batch)
    gradient=ca.gradient(lamf*objective+ca.dot(lamg,constraints),x)
    product=ca.jtimes(gradient,x,direction)
    kernel=ca.Function('hessian_vector_kernel',[x,p,lamf,lamg,direction],[product],{'max_num_dir':1,'jac_penalty':-1.})
    columns=kernel.map('hessian_columns','serial',count,[0,1,2,3],[],{})
    basis=ca.horzcat(ca.DM.eye(n),ca.DM.zeros(n,count*batch-n))
    matrix=columns(x,p,lamf,lamg,basis)[:,:n]
    options={} if jit_options is None else {'jit':True,'jit_name':'franka_hessian_jit','jit_options':jit_options}
    return ca.Function('nlp_hess_l',[x,p,lamf,lamg],[ca.triu(.5*(matrix+matrix.T))],
        ['x','p','lam_f','lam_g'],['hess_gamma_x_x'],options)
