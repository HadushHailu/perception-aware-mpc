"""Single-shooting optimization through motion and future covariance recursion.

Analytical forward sensitivities include camera motion/visibility, information,
process variance, Kalman gains, augmented covariance, and clearance margins.
The physical predictor remains the project's approximate kinematic model.
"""
import time

import mujoco
import numpy as np
from scipy.special import expit,logsumexp

from perception_mpc.controllers.belief_mpc import BeliefNMPC


def skew(v):
    return np.array([[0.,-v[2],v[1]],[v[2],0.,-v[0]],[-v[1],v[0],0.]])


class JointBeliefNMPC(BeliefNMPC):
    def __init__(self,model,scene,reference,control_period,settings,sensor_assumptions,risk_settings,joint_settings,freeze=False):
        super().__init__(model,scene,reference,control_period,settings,sensor_assumptions,"predictive",risk_settings)
        self.joint_settings=joint_settings
        self.freeze=freeze
        self.joint_held=True
        self._problem_frozen=None
        for key in ["fov_transition_width","near_transition_m","spectral_smoothing_m2"]:
            if joint_settings[key]<=0:
                raise ValueError(f"{key} must be positive")
        for key in ["tracking_covariance_weight","estimation_covariance_weight","process_speed_weight"]:
            if joint_settings[key]<0:
                raise ValueError(f"{key} must be nonnegative")

    def camera_information(self,position,dposition,camera,dcamera,rotation,domega,speed2,dspeed2,name):
        """Scalar position information and its derivative for a planned view."""
        s=self.filter.settings
        j=self.joint_settings
        relative=rotation.T@(position-camera)
        derivative=rotation.T@(dposition-dcamera+skew(position-camera)@domega)
        depth=-relative[2]
        ddepth=-derivative[2]
        denom=max(depth,.01)
        ddenom=ddepth if depth>.01 else np.zeros_like(ddepth)
        tangent=np.tan(np.deg2rad(self.model.cam_fovy[self.model.camera(name).id])/2)
        aspect=self.scene["camera"]["width"]/self.scene["camera"]["height"]
        sx=relative[0]/(denom*tangent*aspect)
        sy=relative[1]/(denom*tangent)
        dsx=(derivative[0]-relative[0]*ddenom/denom)/(denom*tangent*aspect)
        dsy=(derivative[1]-relative[1]*ddenom/denom)/(denom*tangent)
        edge2=(relative[0]**2+relative[1]**2)/(denom*tangent)**2
        dedge2=2*(relative[0]*derivative[0]+relative[1]*derivative[1])/(denom*tangent)**2-2*edge2*ddenom/denom
        if edge2>=25:
            edge2,dedge2=25.,np.zeros_like(dedge2)
        factor=1+s["distance_weight"]*(relative@relative)/s["distance_reference_m"]**2+s["speed_weight"]*speed2+s["edge_weight"]*edge2
        dfactor=2*s["distance_weight"]*relative@derivative/s["distance_reference_m"]**2+s["speed_weight"]*dspeed2+s["edge_weight"]*dedge2
        arguments=[(depth-.01)/j["near_transition_m"],(1-sx*sx)/j["fov_transition_width"],(1-sy*sy)/j["fov_transition_width"]]
        darguments=[ddepth/j["near_transition_m"],-2*sx*dsx/j["fov_transition_width"],-2*sy*dsy/j["fov_transition_width"]]
        gates=expit(arguments)
        visibility=float(np.prod(gates))
        dvisibility=visibility*sum((1-gate)*dg for gate,dg in zip(gates,darguments))
        scale=float(self.filter.scales.get(name,np.ones(2))[0])
        variance=s["position_std_m"]**2*scale*factor
        information=visibility/variance
        dinformation=dvisibility/variance-information*dfactor/factor
        return information,dinformation,visibility

    def spectral_margin(self,covariance,derivative):
        tau=self.joint_settings["spectral_smoothing_m2"]
        values,vectors=np.linalg.eigh((covariance+covariance.T)/2)
        spectral=float(tau*logsumexp(values/tau))
        weights=np.exp(values/tau-logsumexp(values/tau))
        matrix=(vectors*weights)@vectors.T
        dspectral=np.einsum("ij,dji->d",matrix,derivative)
        root=np.sqrt(max(spectral,1e-15))
        return self.quantile*root,self.quantile*dspectral/(2*root)

    def rollout(self,flat,q0):
        """Return all candidate geometry and covariance, with exact sensitivities."""
        count=self.n*7
        zero=np.zeros((3,count))
        self.geometry(q0)
        mujoco.mj_camlight(self.model,self.data)
        previous={name:(self.data.cam_xpos[self.model.camera(name).id].copy(),zero.copy()) for name in self.camera_names}
        old_position=self.data.site_xpos[self.site].copy()+self.object_offset
        old_dposition=zero.copy()
        e=self.filter.P[:3,:3].copy()
        t=e+np.eye(3)*self.risk_settings["initial_servo_std_m"]**2
        cross=e.copy()
        de=np.zeros((count,3,3));dt=de.copy();dcross=de.copy()
        b=self.dt*self.risk_settings["tracking_feedback_gain_s_inv"]
        a=1-b
        qbase=self.risk_settings["position_process_std_m_per_sqrt_s"]**2*self.dt
        qs=q0+self.dt*np.cumsum(flat.reshape(self.n,7),axis=0)
        delayed=None
        if self.delivery_delay_steps:
            from perception_mpc.estimation.delayed_covariance import DelayedCovarianceForecast
            delayed=DelayedCovarianceForecast(np.block([[t,cross],[cross.T,e]]),self.dt,
                self.risk_settings["tracking_feedback_gain_s_inv"],self.delivery_delay_steps,count)
        history=[]
        for k,q in enumerate(qs):
            mapping=self.integrator[k*7:(k+1)*7]
            p,r,jp,jr,hand,jhand=self.geometry(q)
            position=p+self.object_offset
            dposition=jp@mapping
            mujoco.mj_camlight(self.model,self.data)
            information=0.
            dinformation=np.zeros(count)
            visibility={}
            for name in self.camera_names:
                cid=self.model.camera(name).id
                camera=self.data.cam_xpos[cid].copy()
                rotation=self.data.cam_xmat[cid].reshape(3,3).copy()
                mujoco.mj_jac(self.model,self.data,self.jp,self.jr,camera,int(self.model.cam_bodyid[cid]))
                dcamera=self.jp[:,:7]@mapping
                domega=self.jr[:,:7]@mapping
                old,old_derivative=previous[name]
                velocity=(camera-old)/self.dt
                dvelocity=(dcamera-old_derivative)/self.dt
                info,dinfo,visible=self.camera_information(position,dposition,camera,dcamera,rotation,domega,
                                                          float(velocity@velocity),2*velocity@dvelocity,name)
                information+=info;dinformation+=dinfo
                visibility[name]=visible
                previous[name]=(camera,dcamera)
            velocity=(position-old_position)/self.dt
            dvelocity=(dposition-old_dposition)/self.dt
            variance=qbase*(1+self.joint_settings["process_speed_weight"]*(velocity@velocity))
            dvariance=qbase*self.joint_settings["process_speed_weight"]*2*velocity@dvelocity
            process=np.eye(3)*variance
            dprocess=dvariance[:,None,None]*np.eye(3)
            delivery_step=k
            if delayed is not None:
                propagated=delayed.step(process,information,dprocess,dinformation)
                t,dt=propagated["tracking"],propagated["dtracking"]
                e,de=propagated["estimation"],propagated["destimation"]
                cross,dcross=propagated["cross"],propagated["dcross"]
                delivery_step=propagated["delivered_capture_step"]
            else:
                prior=e+process
                dprior=de+dprocess
                # D = I-L = (I + information * P_prior)^-1 avoids enormous R
                # or special missing-camera branches at vanishing information.
                correction=np.linalg.inv(np.eye(3)+information*prior)
                dcorrection=-np.einsum("ij,djk,kl->dil",correction,
                                       dinformation[:,None,None]*prior+information*dprior,correction)
                new_t=a*a*t+a*b*(cross+cross.T)+b*b*e+process
                new_dt=a*a*dt+a*b*(dcross+dcross.transpose(0,2,1))+b*b*de+dprocess
                shared=a*cross+b*e+process
                dshared=a*dcross+b*de+dprocess
                new_cross=shared@correction.T
                new_dcross=np.einsum("dij,kj->dik",dshared,correction)+np.einsum("ij,dkj->dik",shared,dcorrection)
                new_e=correction@prior
                new_de=np.einsum("dij,jk->dik",dcorrection,prior)+np.einsum("ij,djk->dik",correction,dprior)
                t,dt,cross,dcross,e,de=new_t,new_dt,new_cross,new_dcross,(new_e+new_e.T)/2,(new_de+new_de.transpose(0,2,1))/2
            margin,dmargin=self.spectral_margin(t,dt)
            history.append({"position":position,"rotation":r,"position_jacobian":jp,"rotation_jacobian":jr,
                            "hand":hand,"hand_jacobian":jhand,"mapping":mapping,"q":q,
                            "tracking":t.copy(),"dtracking":dt.copy(),"estimation":e.copy(),"destimation":de.copy(),
                            "cross":cross.copy(),"margin":margin,"dmargin":dmargin,
                            "information":information,"dinformation":dinformation.copy(),"visibility":visibility,
                            "delivered_capture_step":delivery_step,
                            "process_variance":float(variance),"dprocess_variance":dvariance.copy()})
            old_position,old_dposition=position,dposition
        return history

    def problem(self,elapsed,q0):
        settings=self.settings
        observation={"joint_position":q0,"joint_velocity":np.zeros(7)}
        refs=np.array([self.reference.command(elapsed+(k+1)*self.dt,observation)[0][:7] for k in range(self.n)])
        ref_geometry=[self.geometry(q)[:2] for q in refs]
        start_ref=self.reference.command(elapsed,observation)[0][:7]
        uref=np.diff(np.vstack([start_ref,refs]),axis=0)/self.dt
        self._problem_frozen=self.rollout(self.plan.reshape(-1),q0) if self.freeze else None
        frozen=self._problem_frozen
        active=self.joint_held
        cache={}
        def evaluate(flat):
            if "x" in cache and np.array_equal(cache["x"],flat):
                return cache["result"]
            history=self.rollout(flat,q0)
            u=flat.reshape(self.n,7)
            loss=settings["velocity_reference_weight"]*np.sum((u-uref)**2)
            gradient=2*settings["velocity_reference_weight"]*(u-uref).reshape(-1)
            constraints=[];jacobians=[]
            for k,step in enumerate(history):
                uncertainty=frozen[k] if frozen is not None else step
                mapping=step["mapping"]
                position,rotation=step["position"],step["rotation"]
                jp,jr=step["position_jacobian"],step["rotation_jacobian"]
                pr,rr=ref_geometry[k]
                ep,eq=position-pr,step["q"]-refs[k]
                ori=sum(np.cross(rr[:,i],rotation[:,i]) for i in range(3))
                loss+=settings["position_weight"]*(ep@ep)+settings["joint_reference_weight"]*(eq@eq)+settings["orientation_weight"]*(3-np.trace(rr.T@rotation))
                gradient+=(2*settings["position_weight"]*ep@jp+2*settings["joint_reference_weight"]*eq+settings["orientation_weight"]*ori@jr)@mapping
                margin=uncertainty["margin"] if active else 0.
                dmargin=step["dmargin"] if active and frozen is None else np.zeros(self.n*7)
                if active:
                    wt=self.joint_settings["tracking_covariance_weight"]
                    we=self.joint_settings["estimation_covariance_weight"]
                    loss+=wt*np.trace(uncertainty["tracking"])+we*np.trace(uncertainty["estimation"])
                    if frozen is None:
                        gradient+=wt*np.trace(step["dtracking"],axis1=1,axis2=2)+we*np.trace(step["destimation"],axis1=1,axis2=2)
                constraints.extend(step["q"]-self.limits[:,0]-.005);jacobians.extend(mapping)
                constraints.extend(self.limits[:,1]-.005-step["q"]);jacobians.extend(-mapping)
                radius=np.linalg.norm(self.scene["object"]["size"])/2
                for point,jpoint,extra,is_object in [(position,jp,radius+margin,True),(step["hand"],step["hand_jacobian"],.055,False)]:
                    for obstacle in self.scene["obstacles"]:
                        center=np.r_[obstacle["position_xy"],self.scene["table"]["height"]+obstacle["size"][2]/2]
                        distance,direction=self.box_distance(point,center,np.array(obstacle["size"])/2)
                        constraints.append(distance-extra-settings["obstacle_margin_m"])
                        jacobians.append(direction@jpoint@mapping-(dmargin if is_object else 0))
                constraints.append(position[2]-self.scene["table"]["height"]-self.scene["object"]["size"][2]/2-margin)
                jacobians.append(jp[2]@mapping-dmargin)
            result=(float(loss),gradient,np.array(constraints),np.array(jacobians))
            cache["x"],cache["result"]=flat.copy(),result
            return result
        return evaluate,uref

    def command(self,elapsed,observation):
        start=time.perf_counter()
        reference_time=getattr(self,"reference_elapsed",elapsed)
        encoders={key:observation[key] for key in ["joint_position","joint_velocity"]}
        _,phase=self.reference.command(reference_time,encoders)
        self.joint_held=phase in ["lift","transfer","lower"]
        result=super().command(elapsed,observation)
        if self.filter.initialized:
            selected=self.rollout(self.plan.reshape(-1),encoders["joint_position"])
            used=self._problem_frozen if self.freeze and self._problem_frozen is not None else selected
            self.clearance_tightening=np.array([s["margin"] for s in used]) if self.joint_held else np.zeros(self.n)
            record=self.belief_records[-1]
            record.update({"joint_optimization":not self.freeze,"tightening_m":self.clearance_tightening.tolist(),
                           "tracking_covariances":[s["tracking"].tolist() for s in used],
                           "future_estimation_covariances":[s["estimation"].tolist() for s in used],
                           "selected_path_tracking_covariances":[s["tracking"].tolist() for s in selected],
                           "selected_path_information":[float(s["information"]) for s in selected],
                           "delivered_capture_steps":[s["delivered_capture_step"] for s in selected],
                           "selected_path_visibility":[s["visibility"] for s in selected]})
            self.records[-1]["max_tightening_m"]=float(max(self.clearance_tightening))
            self.records[-1]["covariance_coupled_inside_solve"]=not self.freeze
            self.records[-1]["solve_s"]=time.perf_counter()-start
        return result
