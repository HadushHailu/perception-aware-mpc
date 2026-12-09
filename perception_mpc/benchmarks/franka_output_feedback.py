"""Messerer author output-feedback planner adapted to the shared Franka task.

The author augmented covariance equations and gain optimization are retained
through algebraically equivalent exact-encoder and conditional representations.
Public robot dynamics/cost/sensors replace the mobile-robot problem definition.
Current estimation, pause and post-release control are shared project components.
This is a planner adaptation, not an original-paper reproduction or a guarantee.
"""
import time
import json
import casadi as ca
import numpy as np
from scipy.optimize import OptimizeResult
from perception_mpc.benchmarks.messerer import vecToSymm,verify_vendor
from perception_mpc.benchmarks.franka_kinematics import make_kinematics,box_distance
from perception_mpc.benchmarks.author_symbolics import matrix_graph_solver_class
from perception_mpc.benchmarks.exact_encoder_covariance import exact_encoder_recursion
from perception_mpc.benchmarks.conditional_transcription import conditional_transcription
from perception_mpc.benchmarks.mapped_hessian import mapped_lagrangian_hessian
from perception_mpc.controllers.grasp_mpc import GraspMotionNMPC


class FrankaOutputFeedback(GraspMotionNMPC):
    _backend_cache={}
    def __init__(self,*args,reference_settings,**kwargs):
        super().__init__(*args,**kwargs)
        verify_vendor();self.reference_settings=dict(reference_settings);self.fk=make_kinematics(self.model)
        for key in ['gain_regularization','variance_floor','state_violation_penalty','control_violation_penalty',
                    'joint_process_floor_rad','jacobian_regularization','unavailable_measurement_std_m','solver_tolerance']:
            if not np.isfinite(self.reference_settings[key]) or self.reference_settings[key]<=0:raise ValueError('Invalid '+key)
        if int(self.reference_settings['max_iterations'])!=self.reference_settings['max_iterations'] or self.reference_settings['max_iterations']<1:raise ValueError('Invalid iteration cap')
        if self.reference_settings['encoder_joint_std_rad']!=0:raise ValueError('Exact-encoder specialization requires zero joint measurement noise')
        if self.reference_settings.get('variance_slacks','eliminated') not in ['explicit','eliminated','regularized']:raise ValueError('Unknown variance slack transcription')
        for key in ['max_cpu_time_s']:
            if key in self.reference_settings and (not np.isfinite(self.reference_settings[key]) or self.reference_settings[key]<=0):
                raise ValueError('Invalid '+key)
        self.backend_build_s=0.;self.backend=None;self.author_records=[]

    def problem(self,elapsed,q0):
        self.backend_q0=q0.copy();self.backend_reference_time=elapsed
        evaluate,uref=super().problem(elapsed,q0)
        if not self.held:return evaluate,uref
        obstacles=len(self.scene['obstacles']);ceiling='object_center_max_z_m' in self.scene.get('workspace',{})
        per_node=14+2*obstacles+1+int(ceiling)
        keep=np.ones(self.n*per_node,dtype=bool)
        for k in range(self.n):
            keep[k*per_node+14:k*per_node+14+obstacles]=False
            keep[k*per_node+14+2*obstacles]=False
        def shared_hard(flat):
            loss,gradient,values,jac=evaluate(flat)
            return loss,gradient,values[keep],jac[keep]
        return shared_hard,uref

    def definitions(self):
        n=self.n;s=self.settings;rs=self.reference_settings
        # Parameters: reference q, reference u, frozen joint-noise square root.
        params=dict(nx=10,nu=7,nw=10,ny=10,nv=10,np=63,nsx=0,nsu=0,nsxN=0,
                    N=n,T=n*self.dt,lbs=-np.inf,ubs=np.inf,
                    epsilon_K=rs['gain_regularization'],epsilon_beta=0.,epsilon_var=rs['variance_floor'],
                    constr_x_pen=rs['state_violation_penalty'],constr_u_pen=rs['control_violation_penalty'])
        x=ca.SX.sym('x',10);u=ca.SX.sym('u',7);w=ca.SX.sym('w',10);v=ca.SX.sym('v',10);par=ca.SX.sym('parameters',63)
        q=x[:7];point,r,hand,*cameras=self.fk(q);obj=point+r@x[7:]
        root=ca.reshape(par[14:],7,7)
        xn=ca.vertcat(q+self.dt*u+root@w[:7],x[7:]+self.predictor_settings['offset_diffusion_m_sqrt_s']*np.sqrt(self.dt)*w[7:])
        dynamics=ca.Function('franka_held_dynamics',[x,u,w,par],[xn])
        # Two independent isotropic world-position observations can be fused
        # by adding precisions. Candidate visibility uses public camera geometry.
        precision=0.;noise=self.public_noise;aspect=self.scene['camera']['width']/self.scene['camera']['height']
        for i,name in enumerate(['wrist_rgbd','overview']):
            cp,cr=cameras[2*i:2*i+2];local=cr.T@(obj-cp);depth=-local[2]
            tangent=np.tan(np.deg2rad(self.model.cam_fovy[self.model.camera(name).id])/2)
            edge=ca.sqrt(ca.sumsqr(local[:2])+1e-24)/ca.fmax(depth*tangent,1e-6)
            speed=ca.jacobian(cp,q)@par[7:14]
            factor=1+noise['distance_weight']*ca.sumsqr(local)/noise['distance_reference_m']**2+noise['speed_weight']*ca.sumsqr(speed)+noise['edge_weight']*ca.fmin(edge,5.)**2
            visible=ca.logic_and(depth>.01,ca.logic_and(ca.fabs(local[1])<depth*tangent,ca.fabs(local[0])<depth*tangent*aspect))
            precision+=ca.if_else(visible,1/(noise['position_std_m']**2*factor),0.)
        std=ca.sqrt(1/ca.fmax(precision,1/rs['unavailable_measurement_std_m']**2))
        y=ca.vertcat(q+rs['encoder_joint_std_rad']*v[:7],obj+std*v[7:])
        measurement=ca.Function('franka_measurement',[x,v,par],[y])
        # Mean task cost equals the project's node cost. Expected quadratic
        # terms use first-order pose linearization (Gauss-Newton approximation).
        reference_point,reference_rotation,*_=self.fk(par[:7]);ep=obj-reference_point;eq=q-par[:7]
        orientation_residual=ca.vec(r-reference_rotation)/np.sqrt(2.)
        state_cost=s['position_weight']*ca.sumsqr(ep)+s['orientation_weight']*(3-ca.trace(reference_rotation.T@r))+s['joint_reference_weight']*ca.sumsqr(eq)
        jp=ca.jacobian(obj,x);jo=ca.jacobian(orientation_residual,x)
        weight=s['position_weight']*(jp.T@jp)+s['orientation_weight']*(jo.T@jo)+ca.diag(ca.vertcat(ca.DM.ones(7)*s['joint_reference_weight'],ca.DM.zeros(3)))
        self.linearized_state_weight=ca.Function('linearized_state_weight',[x,par],[weight])
        sx=ca.SX.sym('sx',0);su=ca.SX.sym('su',0);sxn=ca.SX.sym('sxn',0)
        sig=ca.SX.sym('joint_state_control_cov',153);cov=vecToSymm(sig,17)
        def expected_state(p):
            return s['position_weight']*ca.trace(jp@p@jp.T)+s['orientation_weight']*ca.trace(jo@p@jo.T)+s['joint_reference_weight']*ca.trace(p[:7,:7])
        cost=state_cost+s['velocity_reference_weight']*ca.sumsqr(u-par[7:14])+expected_state(cov[:10,:10])+s['velocity_reference_weight']*ca.trace(cov[10:,10:])
        stage=ca.Function('franka_stage_cost',[x,u,sig,sx,su,par],[cost])
        sigN=ca.SX.sym('state_cov',55);terminal=ca.Function('franka_terminal_cost',[x,sigN,sx,sxn,par],[state_cost+expected_state(vecToSymm(sigN,10))])
        constraints=[];deterministic=[self.limits[:,0]+.005-q,q-self.limits[:,1]+.005]
        radius=float(np.linalg.norm(self.scene['object']['size'])/2)
        for obstacle in self.scene['obstacles']:
            center=np.r_[obstacle['position_xy'],self.scene['table']['height']+obstacle['size'][2]/2];half=np.asarray(obstacle['size'])/2
            constraints.append(radius+s['obstacle_margin_m']-box_distance(obj,center,half))
            deterministic.append(.055+s['obstacle_margin_m']-box_distance(hand,center,half))
        constraints.append(self.scene['table']['height']+self.scene['object']['size'][2]/2-obj[2])
        ceiling=self.scene.get('workspace',{}).get('object_center_max_z_m')
        if ceiling is not None:deterministic.append(obj[2]-ceiling)
        state_constr=ca.Function('franka_object_constraints',[x,sx,par],[ca.vertcat(*constraints)])
        limit=s['joint_velocity_limit_rad_s'];control_constr=ca.Function('franka_control_constraints',[u,su,par],[ca.vertcat(u-limit,-u-limit)])
        hard=ca.Function('franka_deterministic_constraints',[x,par],[ca.vertcat(*deterministic)])
        return params,dynamics,measurement,stage,terminal,state_constr,control_constr,hard

    def build_backend(self):
        key=json.dumps([self.scene,self.settings,self.reference_settings,self.public_noise,self.predictor_settings,self.n,self.dt],sort_keys=True)
        if key in self._backend_cache:
            self.backend,self.backend_hard,self.linearized_state_weight,self.backend_template_build_s=self._backend_cache[key]
            self.backend_build_s=0.
            return
        started=time.perf_counter();p,d,y,l,ln,hx,hu,hard=self.definitions()
        backend=matrix_graph_solver_class()(d,y,l,ln,p,constr_state=hx,constr_contr=hu)
        backend.project_generic_covariance=backend.dyn_unc
        backend.dyn_unc=exact_encoder_recursion(d,y,p)
        backend.dyn_unc_mapaccum=backend.dyn_unc.mapaccum(self.n)
        backend.create_solver()
        decision,parameters=backend.decvar,backend.nlp_params
        objective=backend.solver.get_function('nlp_f')(decision,parameters)
        g=backend.solver.get_function('nlp_g')(decision,parameters)
        extra=ca.vec(hard.map(self.n)(backend.Xbar[:,1:],backend.Par_td[:,1:]))
        backend.lbg=list(backend.lbg)+[-np.inf]*int(extra.numel());backend.ubg=np.r_[backend.ubg,np.zeros(int(extra.numel()))]
        rs=self.reference_settings
        all_constraints=ca.vertcat(g,extra)
        backend.project_objective=ca.Function('unscaled_objective',[decision,parameters],[objective])
        backend.project_constraints=ca.Function('unscaled_constraints',[decision,parameters],[all_constraints])
        backend.project_solution=ca.Function('reference_solution',[decision,parameters],
            [backend.Xbar,backend.Ubar,backend.Sigma_vec_all,backend.K_fb_vec_all,backend.K_ob_vec_all])
        # Exact single-shooting condensation of the author transcription.
        # Covariance follows the original augmented recursion and remains PSD
        # by construction. Beta is minimized analytically: expected ReLU penalty
        # is nondecreasing in variance and epsilon_beta is zero.
        parmatrix=ca.reshape(parameters,63,self.n+1)
        slacks={}
        controls,gains,initial,sigma0,xall,full,condensed_objective=conditional_transcription(
            d,y,l,ln,hx,hu,parameters,self.n,self.dt,self.predictor_settings['offset_diffusion_m_sqrt_s'],rs,slacks)
        if int(full.numel())!=int(decision.numel()):raise RuntimeError('Author transcription packing changed')
        base_z=ca.veccat(controls,gains);z=ca.vertcat(base_z,slacks['variables']);condensed_parameters=ca.vertcat(parameters,initial,sigma0)
        backend.project_initial_slacks=ca.Function('initial_variance_slacks',[base_z,condensed_parameters],[slacks['initial']])
        backend.project_slack_count=int(slacks['variables'].numel())
        backend.project_expand=ca.Function('expand_reference',[z,condensed_parameters],[full])
        condensed_hard=ca.vertcat(ca.vec(hard.map(self.n)(xall[:,1:],parmatrix[:,1:])),ca.vec(controls-self.settings['joint_velocity_limit_rad_s']),ca.vec(-controls-self.settings['joint_velocity_limit_rad_s']))
        condensed_hard=ca.vertcat(condensed_hard,slacks['constraints'])
        backend.project_condensed_constraints=ca.Function('condensed_constraints',[z,condensed_parameters],[condensed_hard])
        backend.project_condensed_count=int(condensed_hard.numel())
        backend.project_condensed_objective=ca.Function('condensed_objective',[z,condensed_parameters],[condensed_objective])
        backend.project_condensed_gradient=ca.Function('condensed_gradient',[z,condensed_parameters],[ca.gradient(condensed_objective,z)])
        # Feedback gains and velocities have very different curvature scales.
        # This invertible variable scaling leaves every gain unrestricted.
        slack_scale=np.r_[np.ones(14*(self.n-1)),np.full(int(hx.size1_out(0))*self.n,1e-4)] if backend.project_slack_count else np.zeros(0)
        scale=np.r_[np.ones(7*self.n),np.full(70*(self.n-1),rs.get('gain_variable_scale',100.)),slack_scale]
        backend.project_lower_bounds=np.r_[np.full(int(base_z.numel()),-np.inf),rs['variance_floor']/slack_scale]
        zs=ca.MX.sym('scaled_controls_gains',int(z.numel()));physical=ca.times(ca.DM(scale),zs)
        backend.project_variable_scale=scale
        scaled_objective=backend.project_condensed_objective(physical,condensed_parameters)
        scaled_constraints=backend.project_condensed_constraints(physical,condensed_parameters)
        hessian_options={}
        if rs.get('hessian_approximation','exact')=='exact':
            jit_options={'flags':rs.get('jit_flags',['-O2'])} if rs.get('jit',False) else None
            hessian_options['hess_lag']=mapped_lagrangian_hessian(zs,condensed_parameters,scaled_objective,scaled_constraints,rs.get('ad_batch_size',8),jit_options)
        resource_options={}
        if 'max_cpu_time_s' in rs:resource_options['ipopt.max_cpu_time']=rs['max_cpu_time_s']
        backend.solver=ca.nlpsol('franka_reference','ipopt',{'x':zs,'p':condensed_parameters,
            'f':scaled_objective,'g':scaled_constraints},
            {'ipopt.print_level':0,'print_time':False,'ipopt.sb':'yes','ipopt.max_iter':rs['max_iterations'],
             'ipopt.tol':rs['solver_tolerance'],'ipopt.acceptable_iter':0,'ipopt.bound_relax_factor':0.,'ipopt.mu_strategy':'adaptive',
             'ipopt.hessian_approximation':rs.get('hessian_approximation','exact'),'jit':rs.get('jit',False),'jit_name':'franka_of_jit',
             'jit_options':{'flags':rs.get('jit_flags',['-O2'])},**hessian_options,**resource_options})
        self.backend=backend;self.backend_hard=hard;self.backend_build_s=time.perf_counter()-started
        self.backend_template_build_s=self.backend_build_s
        self._backend_cache[key]=(backend,hard,self.linearized_state_weight,self.backend_template_build_s)

    def joint_noise_root(self,q0,guess):
        # Map the frozen first-horizon tool-error covariance into joint space.
        # Independent repetitions are an explicit Markov approximation; they
        # do not reproduce the empirical table's full horizon correlations.
        point,r,jp,*_=self.geometry(q0);future=self.geometry(q0+self.dt*guess[0])[0]
        c=self.motion_model.covariance(.1,future-point,r)
        inverse=jp.T@np.linalg.solve(jp@jp.T+self.reference_settings['jacobian_regularization']*np.eye(3),np.eye(3))
        qcov=inverse@c@inverse.T+self.reference_settings['joint_process_floor_rad']**2*np.eye(7)
        return np.linalg.cholesky((qcov+qcov.T)/2)

    def riccati_gain_seed(self,refs,parameters):
        """Finite-horizon LQR initialization; all future gains stay free in NLP."""
        b=np.vstack([self.dt*np.eye(7),np.zeros((3,7))]);r=self.settings['velocity_reference_weight']*np.eye(7)
        weights=[np.asarray(self.linearized_state_weight(np.r_[q,self.grasp_filter.x],parameters[:,k])) for k,q in enumerate(refs)]
        value=weights[-1];gains=[]
        for k in reversed(range(self.n)):
            gain=-np.linalg.solve(r+b.T@value@b,b.T@value)
            closed=np.eye(10)+b@gain;value=weights[k]+closed.T@value@closed+gain.T@r@gain
            gains.append(gain)
        gains=gains[::-1]
        return np.column_stack([gain.reshape(-1,order='F') for gain in gains[1:]])

    def optimize(self,evaluate,guess):
        if not self.held:return super().optimize(evaluate,guess)
        started=time.perf_counter()
        if self.backend is None:self.build_backend()
        backend=self.backend;q0=self.backend_q0;time0=self.backend_reference_time
        refs=np.array([self.reference.command(time0+k*self.dt,{'joint_position':q0,'joint_velocity':np.zeros(7)})[0][:7] for k in range(self.n+1)])
        urefs=np.diff(refs,axis=0)/self.dt
        root=self.joint_noise_root(q0,guess.reshape(self.n,7))
        parameters=np.zeros((63,self.n+1));parameters[:7]=refs.T
        parameters[7:14]=np.vstack([urefs,urefs[-1]]).T;parameters[14:]=root.reshape(-1,order='F')[:,None]
        backend.set_value_par(parameters)
        x0=np.r_[q0,self.grasp_filter.x];p0=np.zeros((10,10));rotation=self.geometry(q0)[1]
        p0[7:,7:]=rotation.T@self.filter.P@rotation
        backend.set_value_x0(x0);backend.set_value_P0(p0)
        velocity=guess.reshape(self.n,7).T
        exception=None
        try:
            from ellipsoid_utils import symmToVec
            pars=ca.vertcat(backend.pars_val,x0,symmToVec(backend.Sigma0_val))
            gain_seed=getattr(self,'gain_seed',None)
            if gain_seed is None:gain_seed=self.riccati_gain_seed(refs,parameters)
            initial_plan=ca.veccat(velocity,gain_seed)
            if backend.project_slack_count:initial_plan=ca.vertcat(initial_plan,backend.project_initial_slacks(initial_plan,pars))
            sol=backend.solver(x0=np.asarray(initial_plan).ravel()/backend.project_variable_scale,p=pars,
                               lbx=backend.project_lower_bounds,ubx=np.inf,lbg=-np.inf,ubg=np.zeros(backend.project_condensed_count))
            physical=np.asarray(sol['x']).ravel()*backend.project_variable_scale
            backend.init_guess=backend.project_expand(physical,pars)
            X,U,Sigma,K,_=backend.project_solution(backend.init_guess,backend.pars_val)
            backend.Ubar_opt=np.asarray(U);backend.Sigma_opt=[np.asarray(ca.evalf(vecToSymm(Sigma[:,i],20))) for i in range(self.n+1)]
            backend.K_fb_opt=[np.asarray(K[:,i]).reshape(7,10,order='F') for i in range(self.n)]
            generic_covariance_residual=0.
            for k in range(self.n):
                original=backend.project_generic_covariance(Sigma[:,k],K[:,k],X[:,k],U[:,k],X[:,k+1],parameters[:,k])[0]
                delta=np.asarray(original-Sigma[:,k+1])
                generic_covariance_residual=max(generic_covariance_residual,float(np.max(np.abs(delta)))) if np.isfinite(delta).all() else np.inf
            accepted=bool(backend.solver.stats()['success'])
        except Exception as error:accepted=False;exception=str(error)
        stats=backend.solver.stats();candidate=np.asarray(backend.Ubar_opt).T if exception is None else np.zeros((self.n,7))
        # Acceptance checks the author NLP including dynamics/covariance/hard
        # constraints, not the project's different hard object chance bounds.
        residual=np.asarray(backend.project_constraints(backend.init_guess,backend.pars_val)).reshape(-1) if exception is None else np.array([np.inf])
        decision=np.asarray(backend.init_guess).reshape(-1)
        finite_residual=exception is None and np.isfinite(residual).all() and np.isfinite(decision).all()
        violation=max(0.,float(np.max(np.r_[np.asarray(backend.lbg)-residual,residual-np.asarray(backend.ubg),backend.lb_decvar-decision,decision-backend.ub_decvar]))) if finite_residual else np.inf
        covariance_finite=exception is None and all(np.isfinite(c).all() for c in backend.Sigma_opt)
        covariance_minimum=min(float(np.linalg.eigvalsh((c+c.T)/2).min()) for c in backend.Sigma_opt) if covariance_finite else -np.inf
        expected_value=float(backend.project_objective(backend.init_guess,backend.pars_val)) if exception is None else np.inf
        finite=np.isfinite(candidate).all() and np.isfinite(violation) and np.isfinite(covariance_minimum) and np.isfinite(expected_value)
        accepted=accepted and finite and violation<=self.settings['feasibility_tolerance']
        accepted=accepted and exception is None and np.isfinite(generic_covariance_residual) and generic_covariance_residual<=1e-8
        accepted=accepted and covariance_minimum>=-1e-8
        if accepted:self.gain_seed=np.column_stack([np.asarray(K)[:,2:],np.asarray(K)[:,-1]])
        record={'reference_time_s':time0,'accepted':accepted,'solver_converged':bool(stats.get('success',False)),'return_status':stats.get('return_status'),'iterations':int(stats.get('iter_count',0)),
            'nlp_constraint_violation':violation,'solve_s':time.perf_counter()-started,'build_s':self.backend_build_s,'exception':exception,
            'minimum_augmented_covariance_eigenvalue':covariance_minimum,
            'generic_author_covariance_residual':generic_covariance_residual if exception is None else None,
            'initial_state_covariance':p0.tolist(),'joint_process_covariance':(root@root.T).tolist(),
            'candidate_velocity_plan':candidate.tolist()}
        iteration_stats=stats.get('iterations',{})
        record['final_solver_residuals']={name:float(iteration_stats[name][-1]) for name in ['inf_pr','inf_du','mu']
                                          if name in iteration_stats and len(iteration_stats[name])}
        if exception is None:
            record.update(state_covariances=[c[:10,:10].tolist() for c in backend.Sigma_opt],feedback_gains=[k.tolist() for k in backend.K_fb_opt],
                          planned_states=np.asarray(X).T.tolist(),
                          expected_objective=expected_value)
        self.author_records.append(record)
        every=int(self.reference_settings.get('progress_every',0))
        if every>0 and len(self.author_records)%every==0:
            print(f"REFERENCE update={len(self.author_records)} reference_s={time0:.1f} accepted={accepted} status={record['return_status']} iterations={record['iterations']} solve_s={record['solve_s']:.3f}",flush=True)
        # The parent command checks its own problem's constraints. Mark the
        # differing author soft-object semantics explicitly in problem().
        candidate_return=candidate if np.isfinite(candidate).all() else np.zeros_like(candidate)
        return OptimizeResult(x=candidate_return.ravel(),fun=float(evaluate(candidate_return.ravel())[0]),success=accepted,status=0 if accepted else 1,
                              nit=record['iterations'],message=stats.get('return_status',str(exception)))

    def command(self,elapsed,observation):
        previous=len(self.author_records)
        command,phase=super().command(elapsed,observation)
        if len(self.author_records)>previous:self.author_records[-1].update(time_s=elapsed,parent_accepted=bool(self.records[-1]['accepted']))
        self.belief_records[-1].update(constraint_slack_scope='counterfactual project directional margins, not reference constraints',
            future_camera_updates_assumed=bool(self.held),reference_uncertainty_log='author_optimizer.json')
        return command,phase
