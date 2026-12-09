"""Opt-in joint directional chance-proxy MPC with delayed future observations.

Reuses the published-reference adapter's public robot/cost definitions and LQR
initialization, with explicit attribution. The prediction/constraints here add
candidate-dependent belief propagation, a fixed-lag grasp-error window and hard
directional state/input Gaussian margins. This is experimental, not a safety or
real-time certificate. Existing baseline and archived results remain separate.
"""
from perception_mpc.simulation.placement_support import support_height
import json
import time
import casadi as ca
import numpy as np
from scipy.optimize import OptimizeResult
from scipy.stats import norm
from perception_mpc.benchmarks.franka_output_feedback import FrankaOutputFeedback
from perception_mpc.benchmarks.mapped_hessian import mapped_lagrangian_hessian
from perception_mpc.controllers.grasp_mpc import GraspMotionNMPC
from perception_mpc.controllers.joint_directional_model import build_graph,pack


class JointDirectionalNMPC(FrankaOutputFeedback):
    _joint_backend_cache={}

    def __init__(self,*args,joint_settings,**kwargs):
        self.joint_settings=dict(joint_settings)
        comparison=joint_settings.get('comparison_mode','joint')
        if comparison not in ['joint','frozen_gaussian','deterministic']:
            raise ValueError('Unknown common-model comparison mode')
        if comparison!='joint' and joint_settings.get('feedback_parameterization')!='task_space':
            raise ValueError('Common-model ablations require task_space feedback')
        # Shared symbolic model definitions need the reference adapter settings.
        reference=dict(gain_regularization=joint_settings['gain_regularization'],variance_floor=1e-10,
                       state_violation_penalty=1000.,control_violation_penalty=1000.,encoder_joint_std_rad=0.,
                       joint_process_floor_rad=joint_settings['joint_process_floor_rad'],jacobian_regularization=joint_settings['jacobian_regularization'],
                       unavailable_measurement_std_m=1000.,max_iterations=joint_settings['max_iterations'],solver_tolerance=joint_settings['solver_tolerance'])
        super().__init__(*args,reference_settings=reference,**kwargs)
        if self.n<2:raise ValueError('Joint feedback optimization requires at least two horizon steps')
        if joint_settings.get('feedback_parameterization','full_joint') not in ['task_space','full_joint']:raise ValueError('Unknown feedback parameterization')
        if joint_settings.get('obstacle_representation','sdf') not in ['sdf','separating_planes']:raise ValueError('Unknown obstacle representation')
        if joint_settings['hessian_approximation'] not in ['exact','limited-memory','nominal-gauss-newton']:raise ValueError('Unknown Hessian approximation')
        limit=joint_settings.get('task_space_gain_limit_s_inv',20.)
        if not np.isfinite(limit) or limit<=0:raise ValueError('Invalid task-space gain bound')
        count=joint_settings.get('max_consecutive_rejections',3)
        if not isinstance(count,int) or isinstance(count,bool) or count<1:raise ValueError('Invalid consecutive rejection limit')
        for key in ['projection_variance_floor','input_variance_floor','fov_transition_width','near_transition_m','gain_variable_scale','max_cpu_time_s']:
            if not np.isfinite(joint_settings[key]) or joint_settings[key]<=0:raise ValueError('Invalid '+key)
        for key in ['process_speed_weight','future_information_scale']:
            if not np.isfinite(joint_settings[key]) or joint_settings[key]<0:raise ValueError('Invalid '+key)
        if joint_settings['future_information_scale']>1:raise ValueError('Future information scale must be at most one')
        if not 0<joint_settings['input_risk_budget']<.5:raise ValueError('Invalid input risk budget')
        self.input_quantile=float(norm.ppf(1-joint_settings['input_risk_budget']/max(1,14*(self.n-1))))
        if self.expected_camera_delay_s<0 or not np.isfinite(self.expected_camera_delay_s):raise ValueError('Invalid known camera delay')
        if self.delivery_delay_steps>joint_settings['max_delay_steps']:raise ValueError('Known delay exceeds configured error-window support')
        self.gripper_geometry=None;self.gripper_geometry_metadata=None
        if joint_settings.get('gripper_geometry','legacy_sphere')=='convex_envelope':
            if joint_settings.get('obstacle_representation')!='separating_planes':
                raise ValueError('Gripper envelope requires separating planes')
            from perception_mpc.controllers.gripper_geometry import make_gripper_geometry
            self.gripper_geometry,self.gripper_geometry_metadata=make_gripper_geometry(self.model)
            q=ca.SX.sym('gripper_constraint_q',7)
            points=self.gripper_geometry(q)
            self.gripper_points_jacobian=ca.Function('gripper_points_jacobian',[q],[points,ca.jacobian(ca.vec(points),q)])
        elif joint_settings.get('gripper_geometry','legacy_sphere')!='legacy_sphere':
            raise ValueError('Unknown gripper geometry')
        self.joint_records=[];self.gain_seed=None;self.graph=None;self.backend=None
        self.terminated=False;self.termination_reason=None;self.consecutive_rejections=0

    def gripper_constraints(self,q,mapping):
        values,jacobians=[],[]
        points,jacobian=map(np.asarray,self.gripper_points_jacobian(q))
        jacobian=jacobian.reshape(points.shape[1],3,7)
        # Each supporting plane separates every envelope vertex from the box.
        hand=self.geometry(q)[4]
        for obstacle in self.scene['obstacles']:
            center=np.r_[obstacle['position_xy'],self.scene['table']['height']+obstacle['size'][2]/2]
            half=np.array(obstacle['size'])/2
            _,normal=self.box_distance(hand,center,half)
            support=normal@center+abs(normal)@half
            # Use all vertices: these derivatives are exact at an outside-box
            # feature with constant face normal, and conservative constraints.
            distances=normal@points-support-self.settings['obstacle_margin_m']
            # Normal changes at corners; include its analytic derivative there.
            from perception_mpc.estimation.directional_constraints import box_distance_hessian
            dn=box_distance_hessian(hand,center,half,normal)
            jhand=self.geometry(q)[5];dnormal=dn@jhand
            sign=np.sign(normal);support_point=center+sign*half
            for i in range(points.shape[1]):
                values.append(distances[i])
                jacobians.append((normal@jacobian[i]+(points[:,i]-support_point)@dnormal)@mapping)
        for i in range(points.shape[1]):
            values.append(points[2,i]-self.scene['table']['height']-self.settings['obstacle_margin_m'])
            jacobians.append(jacobian[i,2]@mapping)
        return values,jacobians

    def problem(self,elapsed,q0):
        evaluate,uref=super().problem(elapsed,q0)
        if self.gripper_geometry is None:return evaluate,uref
        def with_gripper(flat):
            loss,gradient,values,jacobian=evaluate(flat)
            extra=[];extra_jac=[]
            for k,q in enumerate(q0+self.dt*np.cumsum(flat.reshape(self.n,7),axis=0)):
                mapping=np.zeros((7,self.n*7))
                for j in range(k+1):mapping[:,7*j:7*(j+1)]=self.dt*np.eye(7)
                v,j=self.gripper_constraints(q,mapping);extra.extend(v);extra_jac.extend(j)
            return loss,gradient,np.r_[values,extra],np.vstack([jacobian,extra_jac])
        return with_gripper,uref

    def obstacle_tightening(self,step,point,center,half_size,direction):
        if self.held and self.joint_settings.get('comparison_mode')=='deterministic':
            return 0.,np.zeros(3)
        if not self.held:return super().obstacle_tightening(step,point,center,half_size,direction)
        from perception_mpc.estimation.directional_constraints import gaussian_directional_margin,box_distance_hessian
        covariance=self.prediction_covariances[step]+self.joint_settings['projection_variance_floor']*np.eye(3)
        return gaussian_directional_margin(covariance,direction,self.quantile,box_distance_hessian(point,center,half_size,direction))

    def table_tightening(self,step):
        if self.held and self.joint_settings.get('comparison_mode')=='deterministic':return 0.
        if not self.held:return super().table_tightening(step)
        return self.quantile*np.sqrt(max(0.,self.prediction_covariances[step][2,2])+self.joint_settings['projection_variance_floor'])

    def separating_planes(self,q0,guess):
        """Public box supporting planes, frozen within a solve, not covariance."""
        result=np.zeros((8*len(self.scene['obstacles']),self.n))
        for k,q in enumerate(q0+self.dt*np.cumsum(guess.reshape(self.n,7),axis=0)):
            position,rotation,_,_,hand,_=self.geometry(q);obj=position+rotation@self.grasp_filter.x
            for j,obstacle in enumerate(self.scene['obstacles']):
                center=np.r_[obstacle['position_xy'],self.scene['table']['height']+obstacle['size'][2]/2];half=np.array(obstacle['size'])/2
                for slot,point in [(0,obj),(4,hand)]:
                    _,normal=self.box_distance(point,center,half)
                    result[8*j+slot:8*j+slot+3,k]=normal
                    result[8*j+slot+3,k]=normal@center+np.abs(normal)@half
        return result

    def audit_constraint_margins(self,q0):
        if not self.held or self.joint_settings.get('obstacle_representation','sdf')!='separating_planes' or not hasattr(self,'selected_planes'):
            return super().audit_constraint_margins(q0)
        audit={name:[] for name in ['object_obstacle','hand_obstacle','table','ceiling']};margins=[]
        radius=np.linalg.norm(self.scene['object']['size'])/2
        for k,q in enumerate(q0+self.dt*np.cumsum(self.plan,axis=0)):
            position,rotation,_,_,hand,_=self.geometry(q);obj=position+rotation@self.grasp_filter.x;object_slacks=[];hand_slacks=[];row=[]
            for j in range(len(self.scene['obstacles'])):
                normal=self.selected_planes[8*j:8*j+3,k];support=self.selected_planes[8*j+3,k]
                margin=0. if self.joint_settings.get('comparison_mode')=='deterministic' else self.quantile*np.sqrt(max(0.,normal@self.prediction_covariances[k]@normal)+self.joint_settings['projection_variance_floor'])
                row.append(float(margin))
                object_slacks.append(float(normal@obj-support-radius-self.settings['obstacle_margin_m']-margin))
                normal_hand=self.selected_planes[8*j+4:8*j+7,k];support_hand=self.selected_planes[8*j+7,k]
                support=float(np.min(normal_hand@np.asarray(self.gripper_geometry(q)))) if self.gripper_geometry is not None else float(normal_hand@hand-.055)
                hand_slacks.append(support-support_hand-self.settings['obstacle_margin_m'])
            margin=self.table_tightening(k);row.append(float(margin));margins.append(row)
            audit['object_obstacle'].append(object_slacks);audit['hand_obstacle'].append(hand_slacks)
            audit['table'].append(float(obj[2]-support_height(self.scene)-self.scene['object']['size'][2]/2-margin))
            ceiling=self.scene.get('workspace',{}).get('object_center_max_z_m')
            if ceiling is not None:audit['ceiling'].append(float(ceiling-obj[2]))
        self.last_constraint_audit=audit
        return margins

    def build_backend(self):
        key=json.dumps([self.scene,self.settings,self.joint_settings,self.public_noise,self.predictor_settings,self.risk_settings,self.n,self.dt,self.delivery_delay_steps],sort_keys=True)
        if key in self._joint_backend_cache:
            self.backend,self.linearized_state_weight,self.backend_template_build_s=self._joint_backend_cache[key]
            self.graph=self.backend['graph'];self.backend_build_s=0.;return
        started=time.perf_counter();definitions=self.definitions();graph=build_graph(self,definitions)
        z,p=graph['z'],graph['p'];s=self.joint_settings;count=int(z.numel())
        rows=graph['gain_rows'];scale=np.r_[np.ones(7*self.n),np.full(rows*(self.n-1),s['gain_variable_scale'])]
        zs=ca.MX.sym('scaled_joint_policy',count);physical=ca.times(ca.DM(scale),zs)
        f=ca.Function('joint_policy_objective',[z,p],[graph['f']]);g=ca.Function('joint_policy_constraints',[z,p],[graph['g']])
        objective=f(physical,p);constraints=g(physical,p)
        hessian={};jit_options={'flags':s['jit_flags']}
        if s['hessian_approximation']=='exact':
            hessian_options={'flags':s.get('hessian_jit_flags',s['jit_flags'])}
            hessian['hess_lag']=mapped_lagrangian_hessian(zs,p,objective,constraints,s['ad_batch_size'],hessian_options if s['jit'] else None)
        if s['hessian_approximation']=='nominal-gauss-newton':
            from perception_mpc.controllers.joint_gauss_newton import nominal_residuals,gauss_newton_hessian
            residuals=ca.Function('joint_nominal_residuals',[z,p],[nominal_residuals(self,graph)])(physical,p)
            hessian['hess_lag']=gauss_newton_hessian(zs,p,residuals,objective,constraints,{'flags':s.get('hessian_jit_flags',['-O0'])} if s['jit'] else None)
        memory_options={}
        if s['hessian_approximation']=='limited-memory':
            memory_options={'ipopt.limited_memory_max_history':int(s.get('limited_memory_max_history',6))}
        solver=ca.nlpsol('joint_directional_policy','ipopt',{'x':zs,'p':p,'f':objective,'g':constraints},
                         {'ipopt.print_level':0,'print_time':False,'ipopt.sb':'yes','ipopt.max_iter':s['max_iterations'],
                          'ipopt.tol':s['solver_tolerance'],'ipopt.acceptable_iter':0,'ipopt.bound_relax_factor':0.,
                          'ipopt.mu_strategy':'adaptive','ipopt.max_cpu_time':s['max_cpu_time_s'],
                          'ipopt.hessian_approximation':'exact' if s['hessian_approximation']=='nominal-gauss-newton' else s['hessian_approximation'],'jit':s['jit'],'jit_name':'joint_directional_jit',
                          'jit_options':jit_options,**hessian,**memory_options})
        output_names=['means','covariances','object_covariances','control_covariances','gains','feedback_parameters','information','visibility','margins']
        forecast=ca.Function('joint_policy_forecast',[z,p],[graph[name] for name in output_names],['policy','parameters'],output_names)
        limit=self.settings['joint_velocity_limit_rad_s']
        gain_limit=s.get('task_space_gain_limit_s_inv',20.) if graph['parameterization']=='task_space' else np.inf
        lower=np.r_[np.full(7*self.n,-limit),np.full(rows*(self.n-1),-gain_limit)]/scale
        upper=np.r_[np.full(7*self.n,limit),np.full(rows*(self.n-1),gain_limit)]/scale
        if s.get('comparison_mode','joint')!='joint':
            fixed=np.zeros(rows*(self.n-1)) if s['comparison_mode']=='deterministic' else np.tile(
                (np.eye(3)*self.risk_settings['tracking_feedback_gain_s_inv']).reshape(-1,order='F'),self.n-1)
            lower[7*self.n:]=fixed/scale[7*self.n:];upper[7*self.n:]=lower[7*self.n:]
        self.backend={'graph':graph,'solver':solver,'objective':f,'constraints':g,'forecast':forecast,'scale':scale,'lower':lower,'upper':upper,
                      'gradient':ca.Function('joint_policy_gradient',[z,p],[ca.gradient(graph['f'],z)]),
                      'jacobian':ca.Function('joint_policy_jacobian',[z,p],[ca.jacobian(graph['g'],z)])}
        self.graph=graph;self.backend_build_s=time.perf_counter()-started;self.backend_template_build_s=self.backend_build_s
        self._joint_backend_cache[key]=(self.backend,self.linearized_state_weight,self.backend_template_build_s)

    def policy_parameters(self,q0,reference_time,guess):
        refs=np.array([self.reference.command(reference_time+k*self.dt,{'joint_position':q0,'joint_velocity':np.zeros(7)})[0][:7] for k in range(self.n+1)])
        urefs=np.diff(refs,axis=0)/self.dt;root=self.joint_noise_root(q0,guess.reshape(self.n,7))
        parameters=np.zeros((63,self.n+1));parameters[:7]=refs.T;parameters[7:14]=np.vstack([urefs,urefs[-1]]).T
        parameters[14:]=root.reshape(-1,order='F')[:,None]
        x0=np.r_[q0,self.grasp_filter.x];rotation=self.geometry(q0)[1];pb=rotation.T@self.filter.P@rotation
        self.selected_planes=self.separating_planes(q0,guess)
        values=ca.vertcat(ca.vec(parameters),x0,pack(ca.DM(pb)),ca.vec(self.selected_planes))
        if self.predictor_settings.get('measurement_noise_adaptation',{}).get('enabled',False):
            values=ca.vertcat(values,self.grasp_filter.measurement_noise_scale)
        if self.joint_settings.get('comparison_mode')=='frozen_gaussian':
            if not hasattr(self,'frozen_forecaster'):
                graph=build_graph(self,self.definitions(),comparison_mode='joint')
                names=['covariances','control_covariances','object_covariances','gains','information','visibility']
                self.frozen_forecaster=ca.Function('common_frozen_forecast',[graph['z'],graph['p']],
                    [graph[name] for name in names])
            fixed=np.tile((np.eye(3)*self.risk_settings['tracking_feedback_gain_s_inv']).reshape(-1,order='F'),self.n-1)
            frozen=self.frozen_forecaster(np.r_[guess,fixed],values)
            self.frozen_forecast_controls=guess.reshape(self.n,7).copy()
            values=ca.vertcat(values,*[ca.vec(value) for value in frozen])
        return values,refs,parameters,pb,root

    def optimize(self,evaluate,guess):
        if not self.held:return GraspMotionNMPC.optimize(self,evaluate,guess)
        started=time.perf_counter()
        if self.backend is None:self.build_backend()
        b=self.backend;pars,refs,stage,pb,root=self.policy_parameters(self.backend_q0,self.backend_reference_time,guess)
        gain=self.gain_seed
        if gain is None:
            if self.graph['parameterization']=='task_space':
                gain=np.tile((np.eye(3)*self.risk_settings['tracking_feedback_gain_s_inv']).reshape(-1,order='F')[:,None],(1,self.n-1))
            else:gain=self.riccati_gain_seed(refs,stage)
        seed=np.r_[guess,np.asarray(gain).reshape(-1,order='F')];solver=b['solver'];exception=None
        seed=np.clip(seed,b['lower']*b['scale'],b['upper']*b['scale'])
        try:
            solution=solver(x0=seed/b['scale'],p=pars,lbx=b['lower'],ubx=b['upper'],lbg=-np.inf,ubg=0.)
            physical=np.asarray(solution['x']).ravel()*b['scale'];values=np.asarray(b['constraints'](physical,pars)).ravel()
            forecast=b['forecast'](policy=physical,parameters=pars);cov=np.asarray(forecast['covariances']);size=self.graph['state_size']
            blocks=[cov[:,i*size:(i+1)*size] for i in range(self.n+1)]
            minimum=min(float(np.linalg.eigvalsh((a+a.T)/2).min()) for a in blocks)
            violation=max(0.,float(np.max(values)),float(np.max(b['lower']-physical/b['scale'])),float(np.max(physical/b['scale']-b['upper'])))
            expected=float(b['objective'](physical,pars));finite=np.isfinite(physical).all() and np.isfinite(cov).all() and np.isfinite(expected) and np.isfinite(values).all()
            if finite:violation=max(violation,max(0.,-float(np.min(evaluate(physical[:7*self.n])[2]))))
            accepted=bool(solver.stats().get('success',False)) and finite and violation<=self.settings['feasibility_tolerance'] and minimum>=-1e-8
        except Exception as error:
            exception=str(error);physical=seed;violation=np.inf;minimum=-np.inf;expected=np.inf;accepted=False;forecast=None
        stats=solver.stats();controls=physical[:7*self.n].reshape(self.n,7)
        if accepted:
            matrix=np.asarray(forecast['feedback_parameters']);self.gain_seed=np.column_stack([matrix[:,1:],matrix[:,-1]])
            applied=forecast
        else:
            # Log the actually selected hold policy separately from a rejected NLP candidate.
            if self.joint_settings.get('comparison_mode')=='frozen_gaussian':
                base_count=63*(self.n+1)+10+6+8*len(self.scene['obstacles'])*self.n
                base_count+=int(self.predictor_settings.get('measurement_noise_adaptation',{}).get('enabled',False))
                hold=self.frozen_forecaster(np.zeros_like(seed),pars[:base_count])
                applied_pars=ca.vertcat(pars[:base_count],*[ca.vec(value) for value in hold])
            else:applied_pars=pars
            applied=b['forecast'](policy=np.zeros_like(seed),parameters=applied_pars)
        self.selected_forecast=applied;self.selected_parameters=pars if accepted else applied_pars
        position_cov=np.asarray(applied['object_covariances'])
        self.prediction_covariances=[position_cov[:,3*i:3*i+3] for i in range(self.n)]
        self.clearance_tightening=np.array([self.quantile*np.sqrt(max(0.,np.linalg.eigvalsh(c).max())+self.joint_settings['projection_variance_floor']) for c in self.prediction_covariances])
        if self.joint_settings.get('comparison_mode')=='deterministic':self.clearance_tightening[:]=0.
        record={'reference_time_s':self.backend_reference_time,'accepted':accepted,'solver_converged':bool(stats.get('success',False)),
                'return_status':stats.get('return_status'),'iterations':int(stats.get('iter_count',0)),'solve_s':time.perf_counter()-started,
                'constraint_violation':violation,'minimum_augmented_covariance_eigenvalue':minimum,'expected_objective':expected,'exception':exception,
                'initial_grasp_covariance':pb.tolist(),'joint_process_covariance':(root@root.T).tolist(),
                'comparison_mode':self.joint_settings.get('comparison_mode','joint'),
                'measurement_noise_variance_scale':self.grasp_filter.measurement_noise_scale,
                'obstacle_representation':self.joint_settings.get('obstacle_representation','sdf'),'separating_planes':self.selected_planes.tolist(),
                'candidate_controls':controls.tolist(),'feedback_parameterization':self.graph['parameterization'],
                'candidate_feedback_parameters':physical[7*self.n:].reshape(self.graph['gain_rows'],self.n-1,order='F').tolist(),
                'candidate_feedback_gains':np.asarray(forecast['gains']).tolist() if forecast is not None else None,
                'delivery_delay_steps':self.delivery_delay_steps,'delivered_capture_steps':self.graph['delivered_capture_steps'],
                'selected_policy':'optimized' if accepted else 'zero_velocity_zero_feedback_hold',
                'selected_forecast':{name:np.asarray(value).tolist() for name,value in applied.items()}}
        residuals=stats.get('iterations',{})
        if self.joint_settings.get('comparison_mode')=='frozen_gaussian':
            record['frozen_forecast_controls']=self.frozen_forecast_controls.tolist()
        record['final_solver_residuals']={name:float(residuals[name][-1]) for name in ['inf_pr','inf_du','mu'] if name in residuals and len(residuals[name])}
        self.joint_records.append(record)
        every=int(self.joint_settings.get('progress_every',0))
        if every and len(self.joint_records)%every==0:print(f"JOINT update={len(self.joint_records)} ref={self.backend_reference_time:.1f} accepted={accepted} status={record['return_status']} iterations={record['iterations']} solve_s={record['solve_s']:.3f}",flush=True)
        returned=controls.ravel() if np.isfinite(controls).all() else np.zeros(7*self.n)
        return OptimizeResult(x=returned,fun=float(evaluate(returned)[0]),success=accepted,status=0 if accepted else 1,nit=record['iterations'],message=str(record['return_status']))

    def command(self,elapsed,observation):
        before=len(self.joint_records);command,phase=GraspMotionNMPC.command(self,elapsed,observation)
        record=self.belief_records[-1]
        comparison=self.joint_settings.get('comparison_mode','joint')
        joint=bool(self.held and comparison=='joint')
        record.update(comparison_mode=comparison,
                      joint_motion_uncertainty_optimization=joint,future_camera_updates_assumed=bool(self.held and comparison!='deterministic'),feedback_gains_optimized=joint,
                      covariance_coupled_inside_solve=joint,future_camera_delay_steps=self.delivery_delay_steps,
                      future_inflight_measurements='not credited; only new candidate captures can update the forecast',
                      uncertainty_log='joint_policy.json')
        if len(self.joint_records)>before:
            latest=self.joint_records[-1];latest.update(time_s=elapsed,parent_accepted=bool(self.records[-1]['accepted']))
            record.update(predicted_object_covariances=[p.tolist() for p in self.prediction_covariances],
                          future_capture_information=np.asarray(self.selected_forecast['information']).ravel().tolist(),
                          delivered_capture_steps=self.graph['delivered_capture_steps'],
                          feedback_parameterization=self.graph['parameterization'],
                          optimized_feedback_norm=float(np.linalg.norm(latest['candidate_feedback_gains'])) if latest['accepted'] and joint else 0.,
                          selected_feedback_norm=float(np.linalg.norm(self.selected_forecast['gains'])))
            self.records[-1].update(comparison_mode=comparison,covariance_coupled_inside_solve=joint,feedback_gains_optimized=joint)
            self.consecutive_rejections=0 if latest['parent_accepted'] else self.consecutive_rejections+1
            if self.consecutive_rejections>=self.joint_settings.get('max_consecutive_rejections',3):
                self.terminated=True;self.termination_reason='Engineering stop after consecutive rejected joint-policy solves; not a certified physical stop'
        return command,phase
