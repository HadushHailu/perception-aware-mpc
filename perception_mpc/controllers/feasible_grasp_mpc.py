"""Opt-in feasibility recovery with nominal arm envelopes and release interlock.

All candidate solves retain the original objective and feasibility tolerance.
A nonconverged candidate is never relabeled as a converged optimization. Guards
are sampled kinematic checks, not certified dynamic stopping constraints.
"""
import time
import numpy as np
from scipy.optimize import minimize
from perception_mpc.controllers.grasp_mpc import GraspMotionNMPC
from perception_mpc.controllers.arm_envelope import ArmEnvelope
from perception_mpc.estimation.directional_constraints import gaussian_directional_margin,box_distance_hessian


class FeasibleGraspNMPC(GraspMotionNMPC):
    def __init__(self,*args,feasibility_settings,**kwargs):
        super().__init__(*args,**kwargs)
        self.feasibility_settings=dict(feasibility_settings);s=self.feasibility_settings
        for name in ['retry_iterations','restoration_iterations','guard_substeps','history_length']:
            if int(s[name])!=s[name] or s[name]<1:raise ValueError(name+' must be a positive integer')
        for name in ['arm_margin_m','recovery_velocity_limit_rad_s','maximum_recovery_s','release_joint_speed_rad_s','release_position_xy_m','release_position_z_m','release_advance_window_s']:
            if not np.isfinite(s[name]) or s[name]<=0:raise ValueError(name+' must be positive and finite')
        self.arm=ArmEnvelope(self,s['arm_margin_m']) if s['arm_envelope'] else None
        self.use_hand_proxy=self.arm is None
        self.planned_q=None;self.history=[];self.motion_paused=False;self.terminated=False
        self.termination_reason=None;self.recovery_start=None;self.released=False;self.recovery_records=[]
        self.last_attempts=[];self.last_command_phase='lift';self.release_wait_start=None;self.dense_arm_normals={}

    def update_estimate(self,elapsed,observation):
        # Until this controller actually opens the gripper, keep the held-object
        # model even if the nominal reference has reached its release boundary.
        if self.released:self.physical_phase='release'
        elif getattr(self,'reference_elapsed',elapsed)>=9.:
            self.physical_phase='lower'
        super().update_estimate(elapsed,observation)

    def shifted_plan(self,q0):
        if self.planned_q is None:return self.plan.copy()
        targets=np.vstack([self.planned_q[1:],self.planned_q[-1]])
        limit=self.settings['joint_velocity_limit_rad_s']
        return np.clip(np.diff(np.vstack([q0,targets]),axis=0)/self.dt,-limit,limit)

    def problem(self,elapsed,q0):
        self.current_q0=q0.copy();self.normal_seed=self.shifted_plan(q0).copy()
        self.dense_arm_normals={}
        if self.arm is not None:
            seed=self.shifted_plan(q0).ravel();self.arm.prepare(q0,seed.reshape(self.n,7))
            for k in range(self.n):
                for fraction in np.linspace(0,1,self.feasibility_settings['guard_substeps']+1)[1:-1]:
                    mapping=self.integrator[k*7:(k+1)*7].copy();mapping[:,k*7:(k+1)*7]-=(1-fraction)*self.dt*np.eye(7)
                    self.geometry(q0+mapping@seed);centers,rotations,_,_=self.arm.geometry(False)
                    self.dense_arm_normals[k,float(fraction)]=self.arm.choose_normals(centers,rotations)

        base,uref=super().problem(elapsed,q0)
        cache={}
        def evaluate(flat):
            if 'x' in cache and np.array_equal(cache['x'],flat):return cache['value']
            loss,gradient,values,jac=base(flat);extra=[];extra_jac=[]
            for k in range(self.n):
                for fraction in np.linspace(0,1,self.feasibility_settings['guard_substeps']+1)[1:-1]:
                    mapping=self.integrator[k*7:(k+1)*7].copy()
                    mapping[:,k*7:(k+1)*7]-=(1-fraction)*self.dt*np.eye(7)
                    q=q0+mapping@flat
                    slack,derivative=self.state_constraints(q,k,arm_normals=self.dense_arm_normals.get((k,float(fraction))))
                    extra.extend(slack);extra_jac.extend(derivative@mapping)
            output=(loss,gradient,np.r_[values,extra],np.vstack([jac,extra_jac]))
            cache.update(x=flat.copy(),value=output);return output
        return evaluate,uref

    def additional_constraints(self,step,q,mapping):
        if self.arm is None:return [],[]
        values,jac=self.arm.constraints(step)
        return values,jac@mapping

    def initial_guess(self,evaluate,uref):
        limit=self.settings['joint_velocity_limit_rad_s']
        seeds={'shifted':self.shifted_plan(self.current_q0).ravel(),
               'legacy':np.clip(.5*self.plan+.5*uref,-limit,limit).ravel(),
               'reference':np.clip(uref,-limit,limit).ravel(),'hold':np.zeros(self.n*7)}
        scored=[]
        for name,seed in seeds.items():
            value=evaluate(seed);violation=max(0.,-float(np.min(value[2])))
            if np.isfinite(value[0]) and np.isfinite(value[2]).all():
                scored.append((violation>self.settings['feasibility_tolerance'],violation if violation>self.settings['feasibility_tolerance'] else 0.,value[0],name,seed))
        if not scored:raise RuntimeError('No finite optimizer initialization')
        selected=min(scored,key=lambda x:x[:4]);self.selected_seed=selected[3]
        self.seed_diagnostics=[{'name':a[3],'violation_mixed_units':a[1],'objective':a[2]} for a in scored]
        return selected[-1]

    def state_constraints(self,q,index,current=False,include_arm=True,with_jacobian=True,arm_normals=None):
        p,r,jp,jr,hand,jhand=self.geometry(q);p,jp=self.object_center(p,r,jp,jr)
        values=[*(q-self.limits[:,0]-.005),*(self.limits[:,1]-.005-q)]
        jac=[*np.eye(7),*-np.eye(7)]
        for is_object,point,jpoint,radius in [(True,p,jp,np.linalg.norm(self.scene['object']['size'])/2),(False,hand,jhand,.055)]:
            if not is_object and not self.use_hand_proxy:continue
            for obstacle in self.scene['obstacles']:
                center=np.r_[obstacle['position_xy'],self.scene['table']['height']+obstacle['size'][2]/2];half=np.asarray(obstacle['size'])/2
                distance,direction=self.box_distance(point,center,half)
                margin,dm=0.,np.zeros(3)
                if is_object:
                    if current and self.held:
                        if self.constraint_mode=='directional':margin,dm=gaussian_directional_margin(self.filter.P,direction,self.quantile,box_distance_hessian(point,center,half,direction))
                        else:margin=self.quantile*np.sqrt(np.linalg.eigvalsh(self.filter.P).max())
                    else:margin,dm=self.obstacle_tightening(index,point,center,half,direction)
                values.append(distance-radius-margin-self.settings['obstacle_margin_m']);jac.append((direction-dm)@jpoint)
        table_margin=self.table_tightening(index)
        if current and self.held:table_margin=self.quantile*np.sqrt(self.filter.P[2,2] if self.constraint_mode=='directional' else np.linalg.eigvalsh(self.filter.P).max())
        values.append(p[2]-self.scene['table']['height']-self.scene['object']['size'][2]/2-table_margin);jac.append(jp[2])
        ceiling=self.scene.get('workspace',{}).get('object_center_max_z_m')
        if ceiling is not None:values.append(ceiling-p[2]);jac.append(-jp[2])
        if include_arm and self.arm is not None:
            v,j=self.arm.constraints(with_jacobian=with_jacobian,frozen_normals=arm_normals)
            if not with_jacobian and arm_normals is not None:
                # SAT axes are sufficient for intersection, but their maximum
                # projection gap is not exact Euclidean clearance. Retain any
                # valid frozen separating plane used by the NLP as well.
                fresh,_=self.arm.constraints(with_jacobian=False)
                v=np.maximum(v,fresh)
            values.extend(v)
            if with_jacobian:jac.extend(j)
        return np.asarray(values),np.asarray(jac) if with_jacobian else None

    def state_slacks(self,q,index,current=False,arm_normals=None):
        return self.state_constraints(q,index,current=current,with_jacobian=False,arm_normals=arm_normals)[0]

    def guard(self,q0,plan):
        if not np.isfinite(plan).all():return False,-np.inf
        if np.max(np.abs(plan))>self.settings['joint_velocity_limit_rad_s']+1e-9:return False,-np.inf
        normals=self.arm.normals[0] if self.arm is not None and self.arm.normals is not None else None
        minimum=float(np.min(self.state_slacks(q0,0,current=True,arm_normals=normals)));previous=q0
        for k,q in enumerate(q0+self.dt*np.cumsum(plan,axis=0)):
            for fraction in np.linspace(0,1,self.feasibility_settings['guard_substeps']+1)[1:]:
                normals=None
                if self.arm is not None and self.arm.normals is not None:
                    normals=self.arm.normals[k] if fraction==1. else self.dense_arm_normals.get((k,float(fraction)))
                minimum=min(minimum,float(np.min(self.state_slacks(previous+fraction*(q-previous),k,arm_normals=normals))))
            previous=q
        return minimum>=-self.settings['feasibility_tolerance'],minimum

    def optimize(self,evaluate,guess):
        self.last_attempts=[];limit=self.settings['joint_velocity_limit_rad_s']
        def attempt(seed,iterations,label):
            started=time.perf_counter()
            result=minimize(lambda x:evaluate(x)[0],seed,jac=lambda x:evaluate(x)[1],method='SLSQP',
                bounds=[(-limit,limit)]*len(seed),constraints=[{'type':'ineq','fun':lambda x:evaluate(x)[2],'jac':lambda x:evaluate(x)[3]}],
                options={'maxiter':iterations,'ftol':self.settings['ftol']})
            finite=np.isfinite(result.x).all() and np.isfinite(result.fun)
            violation=max(0.,-float(np.min(evaluate(result.x)[2]))) if finite else np.inf
            checked,slack=self.guard(self.current_q0,result.x.reshape(self.n,7)) if finite and result.success and violation<=self.settings['feasibility_tolerance'] else (False,None)
            self.last_attempts.append({'stage':label,'solver_converged':bool(result.success),'status':int(result.status),'iterations':int(result.nit),
                'constraint_violation':violation,'guard_passed':checked,'minimum_guard_slack':slack,'elapsed_s':time.perf_counter()-started,'objective':float(result.fun),'candidate_velocity_plan':result.x.reshape(self.n,7).tolist()})
            result.success=bool(result.success and finite and violation<=self.settings['feasibility_tolerance'] and checked)
            return result
        first=attempt(guess,self.settings['max_iterations'],'primary')
        if first.success:return first
        seed=first.x.copy() if np.isfinite(first.x).all() else guess.copy()
        if max(0.,-float(np.min(evaluate(seed)[2])))>self.settings['feasibility_tolerance']:
            # Bounded least-squares restoration, without changing the task cost,
            # hard constraints or their tolerance in the following task solve.
            def restoration(x):
                values=evaluate(x);negative=np.minimum(values[2],0.)
                return .5*(negative@negative)+1e-8*np.sum((x-seed)**2),negative@values[3]+2e-8*(x-seed)
            start=time.perf_counter()
            restored=minimize(lambda x:restoration(x)[0],seed,jac=lambda x:restoration(x)[1],method='L-BFGS-B',
                bounds=[(-limit,limit)]*len(seed),options={'maxiter':self.feasibility_settings['restoration_iterations'],'ftol':1e-12})
            if np.isfinite(restored.x).all():seed=restored.x
            self.last_attempts.append({'stage':'restoration','solver_converged':bool(restored.success),'status':int(restored.status),
                'iterations':int(restored.nit),'elapsed_s':time.perf_counter()-start})
        return attempt(seed,self.feasibility_settings['retry_iterations'],'retry')

    def audit_constraint_margins(self,q0):
        margins=super().audit_constraint_margins(q0)
        if not self.use_hand_proxy:self.last_constraint_audit['hand_obstacle']=[]
        return margins

    def recover(self,q0):
        candidates=[('shifted_backup',self.shifted_plan(q0)),('hold',np.zeros_like(self.plan))]
        speed=self.feasibility_settings['recovery_velocity_limit_rad_s']
        for past in reversed(self.history):
            velocity=np.clip((past-q0)/(self.n*self.dt),-speed,speed)
            candidates.append(('retreat',np.repeat(velocity[None,:],self.n,axis=0)))
        original_plan=self.plan.copy();original_cov=self.prediction_covariances;original_margin=self.clearance_tightening
        for name,plan in candidates:
            # Recovery changes the proposed motion. Reforecast its motion-error
            # lookup instead of retaining a fast previous trajectory's bins.
            self.plan=plan
            covariance,_=self.forecast_covariances(q0);self.prediction_covariances=covariance
            self.clearance_tightening=np.array([self.quantile*np.sqrt(np.linalg.eigvalsh(c).max()) for c in covariance]) if self.held else np.zeros(self.n)
            valid,minimum=self.guard(q0,plan)
            if valid:return name,plan,minimum
        self.plan=original_plan;self.prediction_covariances=original_cov;self.clearance_tightening=original_margin
        return 'unvalidated_hold',np.zeros_like(self.plan),None

    def command(self,elapsed,observation):
        started=time.perf_counter();command,phase=super().command(elapsed,observation)
        record=self.records[-1];q0=observation['joint_position'];self.motion_paused=False
        recovery='none';minimum=None;release_blocked=False
        primary_covariances=[c.tolist() for c in self.prediction_covariances]
        if not record['accepted']:
            recovery,self.plan,minimum=self.recover(q0);command[:7]=q0+self.period*self.plan[0]
            phase=self.last_command_phase;command[7]=255 if self.released else 160;self.motion_paused=True
            if self.recovery_start is None:self.recovery_start=elapsed
            if recovery=='unvalidated_hold' or elapsed-self.recovery_start>=self.feasibility_settings['maximum_recovery_s']:
                self.terminated=True;self.termination_reason='no_validated_recovery' if recovery=='unvalidated_hold' else 'recovery_timeout'
        else:
            self.recovery_start=None;self.planned_q=q0+self.dt*np.cumsum(self.plan,axis=0)
            valid,_=self.guard(q0,np.zeros_like(self.plan))
            if valid:self.history=(self.history+[q0.copy()])[-self.feasibility_settings['history_length']:]
        reference_time=getattr(self,'reference_elapsed',elapsed)
        release_window=phase=='lower' and reference_time>=9.-self.feasibility_settings['release_advance_window_s']
        if (phase in ['release','retreat','settle'] or release_window) and not self.released:
            target=np.r_[self.scene['target']['position_xy'],self.scene['table']['height']+self.scene['object']['size'][2]/2]
            error=self.filter.position-target;s=self.feasibility_settings
            allowed=(record['accepted'] and np.linalg.norm(error[:2])<=s['release_position_xy_m'] and abs(error[2])<=s['release_position_z_m']
                     and np.max(np.abs(observation['joint_velocity']))<=s['release_joint_speed_rad_s'])
            if allowed:self.released=True;phase='release';command[7]=255
            elif not release_window:
                phase='lower';command[7]=160;release_blocked=True;self.motion_paused=True
                if self.release_wait_start is None:self.release_wait_start=elapsed
                if elapsed-self.release_wait_start>=s['maximum_recovery_s']:self.terminated=True;self.termination_reason='release_interlock_timeout'
        if self.released:
            command[7]=255
            if phase in ['lift','transfer','lower']:phase='release'
        self.last_command_phase=phase
        margins=self.audit_constraint_margins(q0)
        self.belief_records[-1].update(object_constraint_tightening_m=margins,constraint_slack_m=self.last_constraint_audit,
            spectral_envelope_m=self.clearance_tightening.tolist(),object_prediction_covariances=[c.tolist() for c in self.prediction_covariances],
            recovery_forecast_refreshed=recovery not in ['none','unvalidated_hold'],tightening_m=[max(row) for row in margins],
            primary_prediction_covariances=primary_covariances)
        record.update(initialization=self.selected_seed,initializations=self.seed_diagnostics,attempts=self.last_attempts,
            encoder_q=q0.tolist(),normal_seed_velocity_plan=self.normal_seed.tolist(),executed_velocity_plan=self.plan.tolist(),
            max_tightening_m=float(np.max(margins)),raw_solver_failures=sum(not r['solver_converged'] for r in self.last_attempts),recovery=recovery,release_blocked=release_blocked,
            motion_paused=self.motion_paused,solve_s=time.perf_counter()-started,guard_substeps=self.feasibility_settings['guard_substeps'])
        if self.arm is not None:
            arm=[]
            for q in q0+self.dt*np.cumsum(self.plan,axis=0):self.geometry(q);arm.append(self.arm.constraints()[0].tolist())
            record['arm_slack_m']=arm
        self.recovery_records.append({'time_s':elapsed,'reference_time_s':getattr(self,'reference_elapsed',elapsed),'mode':recovery,
             'validated_recovery':recovery not in ['none','unvalidated_hold'],'minimum_recovery_slack':minimum,'release_blocked':release_blocked,
             'terminated':self.terminated,'termination_reason':self.termination_reason})
        return command,phase

    def observation_hold(self,elapsed,encoders,previous,phase):
        # The existing pause wrapper has already updated the estimator. Hold the
        # measured configuration, not a possibly stale target still being chased.
        q0=encoders['joint_position']
        covariances,_=self.forecast_covariances(q0);self.prediction_covariances=covariances
        self.clearance_tightening=np.array([self.quantile*np.sqrt(np.linalg.eigvalsh(c).max()) for c in covariances]) if self.held else np.zeros(self.n)
        valid,minimum=self.guard(q0,np.zeros_like(self.plan))
        if not valid:self.terminated=True;self.termination_reason='observation_hold_not_validated'
        self.recovery_records.append({'time_s':elapsed,'mode':'observation_hold','validated_recovery':valid,'minimum_recovery_slack':minimum,
             'terminated':self.terminated,'termination_reason':self.termination_reason})
        return np.r_[q0,255 if self.released else 160],phase
